/*
 * Copyright (C) 2014-2025 Apple Inc. All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 * 1. Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in the
 *    documentation and/or other materials provided with the distribution.
 *
 * THIS SOFTWARE IS PROVIDED BY APPLE INC. AND ITS CONTRIBUTORS ``AS IS''
 * AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO,
 * THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR
 * PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL APPLE INC. OR ITS CONTRIBUTORS
 * BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
 * CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
 * SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
 * INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
 * CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
 * ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF
 * THE POSSIBILITY OF SUCH DAMAGE.
 */

#include "config.h"
#include "ContentExtensionsBackend.h"

#if ENABLE(CONTENT_EXTENSIONS)

#include "Chrome.h"
#include "ChromeClient.h"
#include "CompiledContentExtension.h"
#include "ContentExtension.h"
#include "ContentExtensionsDebugging.h"
#include "ContentRuleListMatchedRule.h"
#include "ContentRuleListResults.h"
#include "DocumentInlines.h"
#include "DocumentLoader.h"
#include "DocumentPage.h"
#include "ExtensionStyleSheets.h"
#include "FrameDestructionObserverInlines.h"
#include "LocalFrameInlines.h"
#include "LocalFrameLoaderClient.h"
#include "RegistrableDomain.h"
#include "ResourceLoadInfo.h"
#include "ScriptController.h"
#include "ScriptSourceCode.h"
#include "Settings.h"
#include "UserContentController.h"
#include <ranges>
#include <wtf/NeverDestroyed.h>
#include <wtf/TZoneMallocInlines.h>
#include <wtf/URL.h>
#include <wtf/text/MakeString.h>

namespace WebCore::ContentExtensions {

WTF_MAKE_TZONE_ALLOCATED_IMPL(ContentExtensionsBackend);

WTF_MAKE_TZONE_ALLOCATED_IMPL(ContentRuleListCollection);

Ref<ContentRuleListCollection> ContentRuleListCollection::create()
{
    return adoptRef(*new ContentRuleListCollection);
}

ContentRuleListCollection::~ContentRuleListCollection()
{
    destroyState(swiftKey());
}

void ContentRuleListCollection::set(const String& identifier, Ref<ContentExtension>&& contentExtension)
{
    m_contentExtensions.set(identifier, WTF::move(contentExtension));
    updateOrder();
}

void ContentRuleListCollection::remove(const String& identifier)
{
    m_contentExtensions.remove(identifier);
    updateOrder();
}

void ContentRuleListCollection::clear()
{
    m_contentExtensions.clear();
    m_ordered.clear();
    updateMatchers();
}

Ref<ContentRuleListCollection> ContentRuleListCollection::isolatedCopy() &&
{
    m_ordered.clear();
    Ref copy = adoptRef(*new ContentRuleListCollection);
    // The matchers move first, so that the copy's updateMatchers() finds each one by its list and builds none.
    moveState(copy);
    copy->m_contentExtensions = crossThreadCopy(std::exchange(m_contentExtensions, { }));
    return copy;
}

void ContentRuleListCollection::updateOrder()
{
    m_ordered = copyToVector(m_contentExtensions.values());
    updateMatchers();
}

ContentExtensionsBackend::ContentExtensionsBackend()
    : m_ruleLists(ContentRuleListCollection::create())
{
}

// A moved-from backend is left empty, as a moved-from HashMap is.
ContentExtensionsBackend::ContentExtensionsBackend(ContentExtensionsBackend&& other)
    : m_ruleLists(std::exchange(other.m_ruleLists, ContentRuleListCollection::create()))
{
}

ContentExtensionsBackend& ContentExtensionsBackend::operator=(ContentExtensionsBackend&& other)
{
    m_ruleLists = std::exchange(other.m_ruleLists, ContentRuleListCollection::create());
    return *this;
}

ContentExtensionsBackend::~ContentExtensionsBackend() = default;

ContentExtensionsBackend::ContentExtensionsBackend(Ref<ContentRuleListCollection>&& ruleLists)
    : m_ruleLists(WTF::move(ruleLists))
{
}

ContentExtensionsBackend ContentExtensionsBackend::isolatedCopy() &&
{
    return ContentExtensionsBackend { WTF::move(m_ruleLists.get()).isolatedCopy() };
}

// FIXME: Port makeSecureIfNecessary and shouldBeMadeSecure to Swift once WebKitAdditions' ContentRuleListAdditions has a
// Swift form. Swift cannot include the .mm that replaces this function in internal builds, and moving only the
// open-source body would have this #if choose between C++ and Swift.
#if USE(APPLE_INTERNAL_SDK)
#import <WebKitAdditions/ContentRuleListAdditions.mm>
#else
static void makeSecureIfNecessary(ContentRuleListResults& results, const URL& url, const URL& redirectFrom = { })
{
    if (redirectFrom.host() == url.host() && redirectFrom.protocolIs("https"_s))
        return;

    if (!url.protocolIs("http"_s))
        return;
    if (url.host() == "www.opengl.org"_s
        || url.host() == "webkit.org"_s
        || url.host() == "download"_s)
        results.summary.madeHTTPS = true;
}
#endif

bool ContentExtensionsBackend::shouldBeMadeSecure(const URL& url)
{
    ContentRuleListResults results;
    makeSecureIfNecessary(results, url);
    return results.summary.madeHTTPS;
}

void ContentExtensionsBackend::addContentExtension(const String& identifier, Ref<CompiledContentExtension> compiledContentExtension, URL&& extensionBaseURL, ContentExtension::ShouldCompileCSS shouldCompileCSS)
{
    ASSERT(!identifier.isEmpty());
    if (identifier.isEmpty())
        return;
    
    auto contentExtension = ContentExtension::create(identifier, WTF::move(compiledContentExtension), WTF::move(extensionBaseURL), shouldCompileCSS);
    m_ruleLists->set(identifier, WTF::move(contentExtension));
}

void ContentExtensionsBackend::removeContentExtension(const String& identifier)
{
    m_ruleLists->remove(identifier);
}

void ContentExtensionsBackend::removeAllContentExtensions()
{
    m_ruleLists->clear();
}

auto ContentExtensionsBackend::actionsFromContentRuleList(size_t index, const String& urlString, const ResourceLoadInfo& resourceLoadInfo, ResourceFlags flags) const -> ActionsFromContentRuleList
{
    Ref contentExtension = m_ruleLists->ordered(index);
    ActionsFromContentRuleList actionsStruct;
    actionsStruct.contentRuleListIdentifier = contentExtension->identifier();

    auto orderedActions = m_ruleLists->orderedActions(index, urlString, resourceLoadInfo.mainDocumentURL.string(), resourceLoadInfo.frameURL.string(), flags);
    actionsStruct.sawIgnorePreviousRules = orderedActions.sawIgnorePreviousRules;
    actionsStruct.actions = WTF::move(orderedActions.actions);
    return actionsStruct;
}

auto ContentExtensionsBackend::actionsForResourceLoad(const ResourceLoadInfo& resourceLoadInfo, NOESCAPE const RuleListFilter& ruleListFilter) const -> Vector<ActionsFromContentRuleList>
{
#if CONTENT_EXTENSIONS_PERFORMANCE_REPORTING
    MonotonicTime addedTimeStart = MonotonicTime::now();
#endif
    auto flags = m_ruleLists->flagsForMatching(resourceLoadInfo);
    if (!flags)
        return { };

    const String& urlString = resourceLoadInfo.resourceURL.string();
    Vector<ActionsFromContentRuleList> actionsVector;
    for (size_t index = 0; index < m_ruleLists->orderedCount(); ++index) {
        if (ruleListFilter(m_ruleLists->ordered(index).identifier()) == ShouldSkipRuleList::Yes)
            continue;
        actionsVector.append(actionsFromContentRuleList(index, urlString, resourceLoadInfo, flags));
    }

#if CONTENT_EXTENSIONS_PERFORMANCE_REPORTING
    MonotonicTime addedTimeEnd = MonotonicTime::now();
    dataLogLn("Time added: "_s, (addedTimeEnd - addedTimeStart).microseconds(), " microseconds "_s, resourceLoadInfo.resourceURL.string());
#endif
    return actionsVector;
}

void ContentExtensionsBackend::forEach(NOESCAPE const Function<void(const String&, ContentExtension&)>& apply) const
{
    for (auto& pair : m_ruleLists->contentExtensions())
        apply(pair.key, pair.value);
}

StyleSheetContents* ContentExtensionsBackend::globalDisplayNoneStyleSheet(const String& identifier) const
{
    RefPtr contentExtension = m_ruleLists->find(identifier);
    return contentExtension ? contentExtension->globalDisplayNoneStyleSheet() : nullptr;
}

std::optional<String> customTrackerBlockingMessageForConsole(const ContentRuleListResults& results, const URL& requestURL, const URL& documentURL)
{
#if ENABLE(ADVANCED_PRIVACY_PROTECTIONS)
    auto message = customTrackerBlockingMessage(results, requestURL, documentURL);
    if (message.isNull())
        return std::nullopt;
    return message;
#else
    UNUSED_PARAM(results);
    UNUSED_PARAM(requestURL);
    UNUSED_PARAM(documentURL);
    return std::nullopt;
#endif
}

ContentRuleListResults ContentExtensionsBackend::processContentRuleListsForLoad(Page& page, const URL& url, OptionSet<ResourceType> resourceType, DocumentLoader& initiatingDocumentLoader, const URL& redirectFrom, NOESCAPE const RuleListFilter& ruleListFilter) const
{
    RefPtr<Document> currentDocument;
    URL mainDocumentURL;
    URL frameURL;
    bool mainFrameContext = false;
    RequestMethod requestMethod = ResourceLoadInfo::readRequestMethod(initiatingDocumentLoader.request().httpMethod());
    auto requestId = WTF::UUID::createVersion4Weak().toString();
    double frameId = 0;
    double parentFrameId = -1;

    if (RefPtr frame = initiatingDocumentLoader.frame()) {
        mainFrameContext = frame->isMainFrame();
        currentDocument = frame->document();
        frameId = mainFrameContext ? 0 : static_cast<double>(frame->frameID().toUInt64());
        parentFrameId = !mainFrameContext && frame->tree().parent() ? static_cast<double>(frame->tree().parent()->frameID().toUInt64()) : -1;

        if (initiatingDocumentLoader.isLoadingMainResource()
            && frame->isMainFrame()
            && resourceType.containsAny({ ResourceType::TopDocument, ResourceType::ChildDocument }))
            mainDocumentURL = url;
        else if (RefPtr page = frame->page())
            mainDocumentURL = page->mainFrameURL();
    }

    if (currentDocument && currentDocument->url().isValid())
        frameURL = currentDocument->url();
    else
        frameURL = url;

    ResourceLoadInfo resourceLoadInfo { url, mainDocumentURL, frameURL, resourceType, mainFrameContext, requestMethod };
    auto flags = m_ruleLists->flagsForMatching(resourceLoadInfo);

    ContentRuleListResults results;
    if (page.httpsUpgradeEnabled())
        makeSecureIfNecessary(results, url, redirectFrom);

    ContentRuleListLoadInputs lists;
    for (size_t index = 0; flags && index < m_ruleLists->orderedCount(); ++index) {
        Ref contentExtension = m_ruleLists->ordered(index);
        if (ruleListFilter(contentExtension->identifier()) == ShouldSkipRuleList::Yes)
            continue;
        auto sameExtensionBaseURL = lists.findIf([&](auto& list) {
            return m_ruleLists->ordered(list.index).extensionBaseURL() == contentExtension->extensionBaseURL();
        });
        lists.append({
            index,
            initiatingDocumentLoader.allowsActiveContentRuleListActionsForURL(contentExtension->identifier(), url),
            static_cast<uint32_t>(sameExtensionBaseURL == notFound ? lists.size() : sameExtensionBaseURL)
        });
    }

    bool urlIsUpgradable = (url.protocolIs("http"_s) || url.protocolIs("ws"_s)) && (!url.port() || WTF::isDefaultPortForProtocol(url.port().value(), url.protocol()));
    auto decision = flags ? m_ruleLists->loadDecision(lists, urlIsUpgradable, url.string(), mainDocumentURL.string(), frameURL.string(), flags) : ContentRuleListLoadDecision { };
    results.summary.blockedLoad = decision.blockedLoad;
    results.summary.madeHTTPS |= decision.madeHTTPS;
    results.summary.blockedCookies = decision.blockedCookies;
    results.summary.hasNotifications = decision.hasNotifications;
    results.summary.redirected = decision.redirected;
    results.results.reserveInitialCapacity(lists.size());

    auto effects = decision.effects.span();
    for (size_t resultIndex = 0; resultIndex < lists.size(); ++resultIndex) {
        Ref contentExtension = m_ruleLists->ordered(lists[resultIndex].index);
        const String& contentRuleListIdentifier = contentExtension->identifier();
        auto& decided = decision.results[resultIndex];
        ContentRuleListResults::Result result { decided.blockedLoad, decided.madeHTTPS, decided.blockedCookies, decided.modifiedHeaders, decided.redirected, { } };
        for (; !effects.empty() && effects.front().result == resultIndex; effects = effects.subspan(1)) {
            auto& action = effects.front().action;
            switch (effects.front().type) {
            case ContentRuleListLoadDecision::EffectType::DisplayNoneSelector: {
                auto& selector = std::get<CSSDisplayNoneSelectorAction>(action.data()).string;
                if (resourceType.containsAny({ ResourceType::TopDocument, ResourceType::ChildDocument }))
                    initiatingDocumentLoader.addPendingContentExtensionDisplayNoneSelector(contentRuleListIdentifier, selector, action.actionID());
                else if (currentDocument)
                    protect(currentDocument->extensionStyleSheets())->addDisplayNoneSelector(contentRuleListIdentifier, selector, action.actionID());
                break;
            }
            case ContentRuleListLoadDecision::EffectType::Notification:
                result.notifications.append(std::get<NotifyAction>(action.data()).string);
                break;
            case ContentRuleListLoadDecision::EffectType::ModifyHeaders:
                results.summary.modifyHeadersActions.append(std::get<ModifyHeadersAction>(action.data()));
                break;
            case ContentRuleListLoadDecision::EffectType::Redirect:
                results.summary.redirectActions.append({ std::get<RedirectAction>(action.data()), contentExtension->extensionBaseURL() });
                break;
            case ContentRuleListLoadDecision::EffectType::ReportIdentifier: {
                auto& reportIdentifierAction = std::get<ReportIdentifierAction>(action.data());
                std::optional<String> initiator;
                std::optional<String> documentId;
                std::optional<String> frameType;

                // FIXME: <rdar://159289161> Include the parentDocumentId parameter once we can make it work with site isolation
                if (currentDocument && resourceType.containsAny({ ResourceType::TopDocument, ResourceType::ChildDocument }))
                    documentId = currentDocument->identifier().toString();

                if (resourceType == ResourceType::TopDocument)
                    frameType = "outermost_frame"_s;
                else if (resourceType == ResourceType::ChildDocument)
                    frameType = "sub_frame"_s;

                if (currentDocument && currentDocument->url().isValid()) {
                    auto domain = RegistrableDomain { frameURL };

                    if (!domain.isEmpty())
                        initiator = domain.string();
                }

                // We set the tabId to -1 because it will be filled in by the web extension context.
                // We create a requestId here since ResourceRequest objects don't have one, and it's a non-optional parameter.
                // We set documentLifecycle to null because that will require Safari API to be implemented.
                page.chrome().client().contentRuleListMatchedRule({ { reportIdentifierAction.identifier, reportIdentifierAction.string, contentRuleListIdentifier }, { frameId, parentFrameId, initiatingDocumentLoader.request().httpMethod(), requestId, -1, ResourceLoadInfo::resourceTypeNameForMatchedRule(resourceType.toRaw()), url.string(), initiator, documentId, std::nullopt, frameType, std::nullopt } });
                break;
            }
            }
        }

        if (!decided.sawIgnorePreviousRules) {
            if (RefPtr styleSheetContents = contentExtension->globalDisplayNoneStyleSheet()) {
                if (resourceType.containsAny({ ResourceType::TopDocument, ResourceType::ChildDocument }))
                    initiatingDocumentLoader.addPendingContentExtensionSheet(contentRuleListIdentifier, *styleSheetContents);
                else if (currentDocument)
                    protect(currentDocument->extensionStyleSheets())->maybeAddContentExtensionSheet(contentRuleListIdentifier, *styleSheetContents);
            }
        }

        results.results.append({ contentRuleListIdentifier, WTF::move(result) });
    }

    if (currentDocument) {
        if (results.summary.madeHTTPS) {
            ASSERT(url.protocolIs("http"_s) || url.protocolIs("ws"_s));
            String newProtocol = url.protocolIs("http"_s) ? "https"_s : "wss"_s;
            currentDocument->addConsoleMessage(MessageSource::ContentBlocker, MessageLevel::Info, makeString("Promoted URL from "_s, url.string(), " to "_s, newProtocol));
        }

        if (results.shouldBlock()) {
            String consoleMessage;
            if (auto message = customTrackerBlockingMessageForConsole(results, url, mainDocumentURL))
                consoleMessage = WTF::move(*message);
            else
                consoleMessage = makeString("Content blocker prevented frame displaying "_s, mainDocumentURL.string(), " from loading a resource from "_s, url.string());
            currentDocument->addConsoleMessage(MessageSource::ContentBlocker, MessageLevel::Info, WTF::move(consoleMessage));

            // Quirk for content-blocker interference with Google's anti-flicker optimization (rdar://problem/45968770).
            // https://developers.google.com/optimize/
            if (currentDocument->settings().googleAntiFlickerOptimizationQuirkEnabled()
                && ((equalLettersIgnoringASCIICase(url.host(), "www.google-analytics.com"_s) && equalLettersIgnoringASCIICase(url.path(), "/analytics.js"_s))
                    || (equalLettersIgnoringASCIICase(url.host(), "www.googletagmanager.com"_s) && equalLettersIgnoringASCIICase(url.path(), "/gtm.js"_s)))) {
                if (RefPtr frame = currentDocument->frame())
                    protect(frame->script())->evaluateIgnoringException(ScriptSourceCode { "try { window.dataLayer.hide.end(); console.log('Called window.dataLayer.hide.end() in frame ' + document.URL + ' because the content blocker blocked the load of the https://www.google-analytics.com/analytics.js script'); } catch (e) { }"_s, JSC::SourceTaintedOrigin::Untainted });
            }
        }
    }

    return results;
}

ContentRuleListResults ContentExtensionsBackend::processContentRuleListsForPingLoad(const URL& url, const URL& mainDocumentURL, const URL& frameURL, const String& httpMethod, MainFrameContext mainFrameContext)
{
    ResourceLoadInfo resourceLoadInfo { url, mainDocumentURL, frameURL, ResourceType::Ping, mainFrameContext == MainFrameContext::Yes, ResourceLoadInfo::readRequestMethod(httpMethod) };
    auto actionTypes = m_ruleLists->actionTypesForLoad(WTF::move(resourceLoadInfo));

    // We currently have not implemented notifications from the NetworkProcess to the UIProcess.
    // We currently have not implemented active actions from the network process (CORS preflight).
    ContentRuleListResults results;
    makeSecureIfNecessary(results, url);
    results.summary.blockedLoad = actionTypes.blocksLoad;
    results.summary.blockedCookies = actionTypes.blocksCookies;
    if (actionTypes.makesHTTPS && (url.protocolIs("http"_s) || url.protocolIs("ws"_s)) && (!url.port() || WTF::isDefaultPortForProtocol(url.port().value(), url.protocol())))
        results.summary.madeHTTPS = true;
    return results;
}

bool ContentExtensionsBackend::shouldBlockLoad(const ResourceLoadInfo& resourceLoadInfo) const
{
    return m_ruleLists->shouldBlockLoad(resourceLoadInfo);
}

const String& ContentExtensionsBackend::displayNoneCSSRule()
{
    static NeverDestroyed<const String> rule(MAKE_STATIC_STRING_IMPL("display:none !important;"));
    return rule;
}

void applyResultsToRequestIfCrossOriginRedirect(ContentRuleListResults&& results, Page* page, ResourceRequest& request)
{
    if (!results.summary.redirected)
        return;

    auto redirectedURLs = ContentRuleListCollection::requestRewrite(request.url(), { }, { }, results.summary.redirectActions).redirectedURLs;
    URL url = redirectedURLs.isEmpty() ? request.url() : redirectedURLs.last();

    if (RegistrableDomain { request.url() } == RegistrableDomain { url })
        return;

    applyResultsToRequest(WTF::move(results), page, request, url);
}

void applyResultsToRequest(ContentRuleListResults&& results, Page* page, ResourceRequest& request, const URL& redirectURL)
{
    if (results.summary.blockedCookies)
        request.setAllowCookies(false);

    if (results.summary.madeHTTPS) {
        ASSERT(!request.url().port() || WTF::isDefaultPortForProtocol(request.url().port().value(), request.url().protocol()));
        request.upgradeInsecureRequest();
    }

    std::ranges::sort(results.summary.modifyHeadersActions, std::ranges::greater { }, &ModifyHeadersAction::priority);

    auto rewrite = ContentRuleListCollection::requestRewrite(request.url(), request.httpHeaderFields(), results.summary.modifyHeadersActions, redirectURL.isEmpty() ? results.summary.redirectActions : RedirectActionsWithBaseURLs { });
    for (auto& edit : rewrite.headerEdits) {
        if (edit.remove)
            request.removeHTTPHeaderField(edit.name);
        else
            request.setHTTPHeaderField(edit.name, edit.value);
    }

    if (redirectURL.isEmpty()) {
        for (auto& url : rewrite.redirectedURLs)
            request.setURL(WTF::move(url));
    } else
        request.setURL(URL { redirectURL });

    if (page && results.shouldNotifyApplication()) {
        results.results.removeAllMatching([](const auto& pair) {
            return !pair.second.shouldNotifyApplication();
        });
        page->chrome().client().contentRuleListNotification(request.url(), results);
    }
}
    
} // namespace WebCore::ContentExtensions

#endif // ENABLE(CONTENT_EXTENSIONS)
