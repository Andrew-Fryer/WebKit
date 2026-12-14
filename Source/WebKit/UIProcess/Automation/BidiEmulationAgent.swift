// Copyright (C) 2026 Apple Inc. All rights reserved.
//
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions
// are met:
// 1. Redistributions of source code must retain the above copyright
//    notice, this list of conditions and the following disclaimer.
// 2. Redistributions in binary form must reproduce the above copyright
//    notice, this list of conditions and the following disclaimer in the
//    documentation and/or other materials provided with the distribution.
//
// THIS SOFTWARE IS PROVIDED BY APPLE INC. AND ITS CONTRIBUTORS ``AS IS''
// AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO,
// THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR
// PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL APPLE INC. OR ITS CONTRIBUTORS
// BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
// CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
// SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
// INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
// CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
// ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF
// THE POSSIBILITY OF SUCH DAMAGE.

#if ENABLE_WEBDRIVER_BIDI

internal import WebCore_Private
internal import WebKit_Internal
internal import wtf

private func jsonArrayBase(_ array: WTF.JSONImpl.Array) -> WTF.JSONImpl.ArrayBase {
    array
}

@_expose(Cxx)
final class BidiEmulationAgentSwiftState {
    private var scrollbarTypeOverridesForBrowsingContexts: [UInt64: WebCore.ScrollbarStyle] = [:]
    private var scrollbarTypeOverridesForUserContexts: [Swift.String: WebCore.ScrollbarStyle] = [:]
    private var scrollbarTypeOverride: WebCore.ScrollbarStyle?

    @used
    init() {}

    @used
    func didCreatePage(_ page: WebKit.WebPageProxy, _ session: WebKit.WebAutomationSession?) {
        applyOverride(for: page, session: session)
    }

    @used
    func setScrollbarTypeOverride(
        _ scrollbarTypeValue: WTF.JSONImpl.Value,
        _ optionalContexts: WTF.JSONImpl.Array?,
        _ optionalUserContexts: WTF.JSONImpl.Array?,
        _ session: WebKit.WebAutomationSession?
    ) -> WTF.String {
        guard let session else {
            return WTF.String(fromUTF8: "InternalError")
        }

        let scrollbarType: WebCore.ScrollbarStyle?
        if scrollbarTypeValue.type() != .Null {
            var scrollbarTypeString = WTF.String()
            _ = scrollbarTypeValue.asString(&scrollbarTypeString)
            switch scrollbarTypeString.description {
            case "classic":
                scrollbarType = .AlwaysVisible
            case "overlay":
                scrollbarType = .Overlay
            default:
                return WTF.String(
                    fromUTF8: "InvalidParameter;The parameter 'scrollbarType' must be \"classic\", \"overlay\" or null."
                )
            }
        } else {
            scrollbarType = nil
        }

        #if WTF_PLATFORM_IOS_FAMILY
        if scrollbarType != nil {
            return WTF.String(
                fromUTF8: "NotImplemented;Scrollbar type overrides are not supported on this platform."
            )
        }
        #endif

        if optionalContexts != nil && optionalUserContexts != nil {
            return WTF.String(
                fromUTF8: "InvalidParameter;The parameters 'contexts' and 'userContexts' cannot both be given."
            )
        }

        if let optionalContexts {
            return applyScrollbarTypeOverride(scrollbarType, toContexts: optionalContexts, session: session)
        }

        if let optionalUserContexts {
            return applyScrollbarTypeOverride(scrollbarType, toUserContexts: optionalUserContexts, session: session)
        }

        scrollbarTypeOverride = scrollbarType
        let pages = WebKit.BidiBrowsingContextAgent.automationControlledPages(session)
        for index in 0..<pages.size() {
            if let page = pages[index].get() {
                applyOverride(for: page, session: session)
            }
        }
        return WTF.String()
    }

    private func scrollbarTypeOverride(for page: WebKit.WebPageProxy, session: WebKit.WebAutomationSession?) -> WebCore.ScrollbarStyle? {
        if let styleOverride = scrollbarTypeOverridesForBrowsingContexts[page.identifier().toUInt64()] {
            return styleOverride
        }

        if let session {
            let userContext = WebKit.BidiEmulationAgentSupport.userContextForPage(session, page).description
            if let styleOverride = scrollbarTypeOverridesForUserContexts[userContext] {
                return styleOverride
            }
        }

        return scrollbarTypeOverride
    }

    private func applyOverride(for page: WebKit.WebPageProxy, session: WebKit.WebAutomationSession?) {
        let styleOverride = scrollbarTypeOverride(for: page, session: session)
        WebKit.BidiEmulationAgentSupport.applyScrollbarStyleOverride(
            page,
            styleOverride != nil,
            styleOverride ?? .AlwaysVisible
        )
    }

    private func applyScrollbarTypeOverride(
        _ scrollbarType: WebCore.ScrollbarStyle?,
        toContexts optionalContexts: WTF.JSONImpl.Array,
        session: WebKit.WebAutomationSession
    ) -> WTF.String {
        let contextsBase = jsonArrayBase(optionalContexts)
        if contextsBase.length() == 0 {
            return WTF.String(fromUTF8: "InvalidParameter;The parameter 'contexts' cannot be empty.")
        }

        var pages: [WebKit.WebPageProxy] = []
        pages.reserveCapacity(contextsBase.length())
        for index in 0..<contextsBase.length() {
            var context = WTF.String()
            _ = contextsBase.get(index).ptr().asString(&context)
            if context.isNull() {
                return WTF.String(fromUTF8: "InvalidParameter;The parameter 'contexts' must contain strings.")
            }

            var pageHandle = WTF.String()
            var frameHandle = WTF.String()
            var errorProtocolString = WTF.String()
            if !WebKit.BidiBrowsingContextAgent.extractBrowsingContextHandles(
                session,
                context,
                &pageHandle,
                &frameHandle,
                &errorProtocolString
            ) {
                return errorProtocolString
            }

            if !frameHandle.isEmpty() {
                return WTF.String(
                    fromUTF8: "InvalidParameter;The parameter 'contexts' must contain top-level browsing contexts."
                )
            }

            guard let page = session.webPageProxyForHandle(pageHandle).get() else {
                return WTF.String(fromUTF8: "FrameNotFound")
            }

            pages.append(page)
        }

        for page in pages {
            let pageID = page.identifier().toUInt64()
            if let scrollbarType {
                scrollbarTypeOverridesForBrowsingContexts[pageID] = scrollbarType
            } else {
                scrollbarTypeOverridesForBrowsingContexts.removeValue(forKey: pageID)
            }
            applyOverride(for: page, session: session)
        }
        return WTF.String()
    }

    private func applyScrollbarTypeOverride(
        _ scrollbarType: WebCore.ScrollbarStyle?,
        toUserContexts optionalUserContexts: WTF.JSONImpl.Array,
        session: WebKit.WebAutomationSession
    ) -> WTF.String {
        let userContextsBase = jsonArrayBase(optionalUserContexts)
        if userContextsBase.length() == 0 {
            return WTF.String(fromUTF8: "InvalidParameter;The parameter 'userContexts' cannot be empty.")
        }

        var userContexts = Set<Swift.String>()
        for index in 0..<userContextsBase.length() {
            var userContext = WTF.String()
            _ = userContextsBase.get(index).ptr().asString(&userContext)
            if userContext.isNull() {
                return WTF.String(fromUTF8: "InvalidParameter;The parameter 'userContexts' must contain strings.")
            }

            if !session.isValidUserContext(userContext) {
                return WTF.String(fromUTF8: "NoSuchUserContext")
            }

            userContexts.insert(userContext.description)
        }

        for userContext in userContexts {
            if let scrollbarType {
                scrollbarTypeOverridesForUserContexts[userContext] = scrollbarType
            } else {
                scrollbarTypeOverridesForUserContexts.removeValue(forKey: userContext)
            }
        }

        let pages = WebKit.BidiBrowsingContextAgent.automationControlledPages(session)
        for index in 0..<pages.size() {
            guard let page = pages[index].get() else {
                continue
            }

            let userContext = WebKit.BidiEmulationAgentSupport.userContextForPage(session, page).description
            if userContexts.contains(userContext) {
                applyOverride(for: page, session: session)
            }
        }
        return WTF.String()
    }
}

#endif
