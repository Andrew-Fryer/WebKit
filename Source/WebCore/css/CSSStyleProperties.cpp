/*
 * Copyright (C) 2025 Samuel Weinig <sam@webkit.org>
 * Copyright (C) 2026 Apple Inc. All rights reserved.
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
 * THIS SOFTWARE IS PROVIDED BY APPLE INC. ``AS IS'' AND ANY
 * EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
 * IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR
 * PURPOSE ARE DISCLAIMED.  IN NO EVENT SHALL APPLE INC. OR
 * CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL,
 * EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO,
 * PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR
 * PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY
 * OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
 * (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
 * OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 */

#include "config.h"
#include "CSSStyleProperties.h"

#include "CSSOMSwiftInterop.h"
#include "CSSPropertyNames.h"
#include "CSSPropertyParser.h"
#include "CSSRule.h"
#include "CSSSerializationContext.h"
#include "CSSStyleSheet.h"
#include "DeprecatedCSSOMValue.h"
#include "Document.h"
#include "HTMLNames.h"
#include "InspectorInstrumentation.h"
#include "JSDOMGlobalObject.h"
#include "JSDOMWindowBase.h"
#include "LocalDOMWindow.h"
#include "MutableStyleProperties.h"
#include "Quirks.h"
#include "Settings.h"
#include "StyleAttributeMutationScope.h"
#include "StyleProperties.h"
#include "StyleSheetContents.h"
#include "StyledElement.h"
#include "WebCore-Swift.h"
#include <array>
#include <wtf/NeverDestroyed.h>
#include <wtf/TZoneMallocInlines.h>

namespace WebCore {

WTF_MAKE_TZONE_ALLOCATED_IMPL(CSSStyleProperties);
WTF_MAKE_TZONE_ALLOCATED_IMPL(PropertySetCSSStyleProperties);
WTF_MAKE_TZONE_ALLOCATED_IMPL(StyleRuleCSSStyleProperties);
WTF_MAKE_TZONE_ALLOCATED_IMPL(InlineCSSStyleProperties);

namespace {

static HashMap<AtomString, CSSPropertyID>& idlPropertyIDCache(uint8_t mode)
{
    RELEASE_ASSERT(mode < 4);
    static NeverDestroyed<std::array<HashMap<AtomString, CSSPropertyID>, 4>> caches;
    return caches.get()[mode];
}

static CSSPropertyID lookupIDLPropertyID(uint8_t mode, const AtomString& attribute)
{
    return idlPropertyIDCache(mode).ensure(attribute, [&] {
        return cssomLookupCSSPropertyFromIDLAttribute(mode, AtomString { attribute });
    }).iterator->value;
}

}

CSSPropertyID CSSStyleProperties::getCSSPropertyIDFromJavaScriptPropertyName(const AtomString& propertyName)
{
    if (propertyName.isEmpty())
        return CSSPropertyID::Invalid;
    // FIXME: Why aren't we memoizing CSS property names we fail to find?
    auto& cache = idlPropertyIDCache(3);
    auto id = cache.get(propertyName);
    if (id == CSSPropertyID::Invalid) {
        id = cssomParseJavaScriptCSSPropertyName(AtomString { propertyName });
        if (id != CSSPropertyID::Invalid)
            cache.add(propertyName, id);
    }
    // FIXME: This exposes properties disabled by settings as enabled if they have already been cached.
    return isExposed(id, static_cast<const Settings*>(nullptr)) ? id : CSSPropertyID::Invalid;
}

String CSSStyleProperties::propertyValueForCamelCasedIDLAttribute(const AtomString& attribute)
{
    return getPropertyValueInternal(lookupIDLPropertyID(0, attribute));
}

ExceptionOr<void> CSSStyleProperties::setPropertyValueForCamelCasedIDLAttribute(const AtomString& attribute, const String& value)
{
    return setPropertyInternal(lookupIDLPropertyID(0, attribute), value, IsImportant::No);
}

String CSSStyleProperties::propertyValueForWebKitCasedIDLAttribute(const AtomString& attribute)
{
    return getPropertyValueInternal(lookupIDLPropertyID(1, attribute));
}

ExceptionOr<void> CSSStyleProperties::setPropertyValueForWebKitCasedIDLAttribute(const AtomString& attribute, const String& value)
{
    return setPropertyInternal(lookupIDLPropertyID(1, attribute), value, IsImportant::No);
}

String CSSStyleProperties::propertyValueForDashedIDLAttribute(const AtomString& attribute)
{
    return getPropertyValueInternal(lookupIDLPropertyID(2, attribute));
}

ExceptionOr<void> CSSStyleProperties::setPropertyValueForDashedIDLAttribute(const AtomString& attribute, const String& value)
{
    return setPropertyInternal(lookupIDLPropertyID(2, attribute), value, IsImportant::No);
}

String CSSStyleProperties::propertyValueForEpubCasedIDLAttribute(const AtomString& attribute)
{
    return getPropertyValueInternal(lookupIDLPropertyID(1, attribute));
}

ExceptionOr<void> CSSStyleProperties::setPropertyValueForEpubCasedIDLAttribute(const AtomString& attribute, const String& value)
{
    return setPropertyInternal(lookupIDLPropertyID(1, attribute), value, IsImportant::No);
}

ExceptionOr<void> CSSStyleProperties::setCssFloat(const String& value)
{
    return setPropertyInternal(CSSPropertyID::Float, value, IsImportant::No);
}

// MARK: - PropertySetCSSStyleProperties

void PropertySetCSSStyleProperties::ref() const
{
    m_propertySet->ref();
}

void PropertySetCSSStyleProperties::deref() const
{
    m_propertySet->deref();
}

ExceptionOr<void> PropertySetCSSStyleProperties::setCssText(const String& text)
{
    StyleAttributeMutationScope mutationScope { parentElement() };
    if (cssomPropertySetStylePropertiesSetCSSText(this, String { text }))
        mutationScope.enqueueMutationRecord();
    return { };
}

RefPtr<DeprecatedCSSOMValue> PropertySetCSSStyleProperties::getPropertyCSSValue(const String& propertyName)
{
    if (isCustomPropertyName(propertyName)) {
        RefPtr<CSSValue> value = protect(m_propertySet)->getCustomPropertyCSSValue(propertyName);
        if (!value)
            return nullptr;
        return wrapForDeprecatedCSSOM(value.get());
    }

    CSSPropertyID propertyID = cssPropertyID(propertyName);
    if (!isExposed(propertyID))
        return nullptr;
    return wrapForDeprecatedCSSOM(protect(m_propertySet)->getPropertyCSSValue(propertyID).get());
}

String PropertySetCSSStyleProperties::getPropertyValue(const String& propertyName)
{
    return cssomPropertySetStylePropertiesOp(this, propertyName, 0).returnText;
}

String PropertySetCSSStyleProperties::getPropertyPriority(const String& propertyName)
{
    return cssomPropertySetStylePropertiesOp(this, propertyName, 1).returnText;
}

String PropertySetCSSStyleProperties::getPropertyShorthand(const String& propertyName)
{
    return cssomPropertySetStylePropertiesOp(this, propertyName, 2).returnText;
}

bool PropertySetCSSStyleProperties::isPropertyImplicit(const String& propertyName)
{
    return cssomPropertySetStylePropertiesOp(this, propertyName, 3).changed;
}

ExceptionOr<void> PropertySetCSSStyleProperties::setProperty(const String& propertyName, const String& value, const String& priority)
{
    StyleAttributeMutationScope mutationScope { parentElement() };
    if (cssomPropertySetStylePropertiesSetProperty(this, propertyName, value, String { priority })) {
        // CSS DOM requires raising SyntaxError of parsing failed, but this is too dangerous for compatibility,
        // see <http://bugs.webkit.org/show_bug.cgi?id=7296>.
        mutationScope.enqueueMutationRecord();
    }
    return { };
}

ExceptionOr<String> PropertySetCSSStyleProperties::removeProperty(const String& propertyName)
{
    StyleAttributeMutationScope mutationScope { parentElement() };
    auto result = cssomPropertySetStylePropertiesOp(this, propertyName, 4);
    if (result.changed)
        mutationScope.enqueueMutationRecord();
    return WTF::move(result.returnText);
}

ExceptionOr<void> PropertySetCSSStyleProperties::setPropertyInternal(CSSPropertyID propertyID, const String& value, IsImportant important)
{
    StyleAttributeMutationScope mutationScope { parentElement() };
    if (cssomPropertySetStylePropertiesSetPropertyInternal(this, propertyID, String { value }, important))
        mutationScope.enqueueMutationRecord();
    return { };
}

bool PropertySetCSSStyleProperties::isExposed(CSSPropertyID propertyID) const
{
    if (propertyID == CSSPropertyID::Invalid)
        return false;

    auto parserContext = cssParserContext();
    bool parsingDescriptor = parserContext->enclosingRuleType && *parserContext->enclosingRuleType != StyleRuleType::Style;

    return WebCore::isExposed(propertyID, &parserContext->propertySettings)
        && (!CSSProperty::isDescriptorOnly(propertyID) || parsingDescriptor);
}

RefPtr<DeprecatedCSSOMValue> PropertySetCSSStyleProperties::wrapForDeprecatedCSSOM(CSSValue* internalValue)
{
    if (!internalValue)
        return nullptr;

    // The map is here to maintain the object identity of the CSSValues over multiple invocations.
    // FIXME: It is likely that the identity is not important for web compatibility and this code should be removed.
    auto& clonedValue = m_cssomValueWrappers.add(internalValue, WeakPtr<DeprecatedCSSOMValue>()).iterator->value;
    if (clonedValue)
        return clonedValue.get();

    auto wrapper = internalValue->createDeprecatedCSSOMWrapper(*this);
    clonedValue = wrapper;
    return wrapper;
}

StyleSheetContents* PropertySetCSSStyleProperties::contextStyleSheet() const
{
    RefPtr cssStyleSheet = parentStyleSheet();
    return cssStyleSheet ? &cssStyleSheet->contents() : nullptr;
}

OptionalOrReference<CSSParserContext> PropertySetCSSStyleProperties::cssParserContext() const
{
    return CSSParserContext(m_propertySet->cssParserMode());
}

Ref<MutableStyleProperties> PropertySetCSSStyleProperties::copyProperties() const
{
    return protect(m_propertySet)->mutableCopy();
}

// MARK: - StyleRuleCSSStyleProperties

StyleRuleCSSStyleProperties::StyleRuleCSSStyleProperties(MutableStyleProperties& propertySet, CSSRule& parentRule)
    : StyleRuleCSSStylePropertiesOwner(propertySet)
    , PropertySetCSSStyleProperties(propertySet)
    , m_parentRuleType(parentRule.styleRuleType())
    , m_parentRule(&parentRule)
{
}

StyleRuleCSSStyleProperties::~StyleRuleCSSStyleProperties() = default;

bool StyleRuleCSSStyleProperties::willMutate()
{
    if (!m_parentRule || !m_parentRule->parentStyleSheet())
        return false;
    protect(protect(m_parentRule)->parentStyleSheet())->willMutateRules();
    return true;
}

void StyleRuleCSSStyleProperties::didMutate(MutationType type)
{
    ASSERT(m_parentRule);
    ASSERT(m_parentRule->parentStyleSheet());

    if (type == MutationType::PropertyChanged)
        m_cssomValueWrappers.clear();

    // Style sheet mutation needs to be signaled even if the change failed. willMutate*/didMutate* must pair.
    protect(protect(m_parentRule)->parentStyleSheet())->didMutateRuleFromCSSStyleDeclaration();
}

CSSStyleSheet* StyleRuleCSSStyleProperties::parentStyleSheet() const
{
    return m_parentRule ? m_parentRule->parentStyleSheet() : nullptr;
}

CSSRule* StyleRuleCSSStyleProperties::parentRule() const
{
    return m_parentRule.get();
}

OptionalOrReference<CSSParserContext> StyleRuleCSSStyleProperties::cssParserContext() const
{
    RefPtr styleSheet = contextStyleSheet();
    if (!styleSheet)
        return PropertySetCSSStyleProperties::cssParserContext();

    auto context = styleSheet->parserContext();
    context.enclosingRuleType = m_parentRuleType;

    return context;
}

void StyleRuleCSSStyleProperties::reattach(MutableStyleProperties& propertySet)
{
    // Update m_propertySet first so that it no longer points to the old property set when it is released.
    m_propertySet = &propertySet;
    setOwnedPropertySet(propertySet);
}

// MARK: - InlineCSSStyleProperties

bool InlineCSSStyleProperties::willMutate()
{
    if (m_parentElement)
        InspectorInstrumentation::willInvalidateStyleAttr(protect(*m_parentElement));
    return true;
}

void InlineCSSStyleProperties::didMutate(MutationType type)
{
    if (type == MutationType::NoChanges)
        return;

    if (type == MutationType::StyleAttributeChanged && m_parentElement) {
        protect(m_parentElement)->dirtyStyleAttribute();
        return;
    }

    m_cssomValueWrappers.clear();

    RefPtr parentElement = m_parentElement.get();
    if (!parentElement)
        return;

    // Inline style changes from JavaScript (e.g., element.style.color = 'red') need to set
    // the mutation bit for innerHTML prefix cache invalidation, since they don't go through
    // the normal attribute change notification path.
    parentElement->setDidMutateSubtreeAfterSetInnerHTMLOnAncestors();
    parentElement->invalidateStyleAttribute();
    InspectorInstrumentation::didInvalidateStyleAttr(*parentElement);
}

CSSStyleSheet* InlineCSSStyleProperties::parentStyleSheet() const
{
    return nullptr;
}

static OptionalOrReference<CSSParserContext> cssParserContextWithMode(const Document& document, CSSParserMode mode)
{
    auto& documentContext = document.cssParserContext();
    if (documentContext.mode == mode)
        return documentContext;

    CSSParserContext context(documentContext);
    context.mode = mode;
    return context;
}

OptionalOrReference<CSSParserContext> InlineCSSStyleProperties::cssParserContext() const
{
    if (!m_parentElement)
        return PropertySetCSSStyleProperties::cssParserContext();

    return cssParserContextWithMode(protect(protect(m_parentElement)->document()), m_propertySet->cssParserMode());
}

// FIXME: Remove these mutation helpers once MutableStyleProperties::setProperty/removeProperty and CSSParserContext import directly into Swift.

bool cssomPropertySetApplyMutation(PropertySetCSSStyleProperties& declaration, CSSPropertyID id, const String& name, const String& value, IsImportant important)
{
    if (id == CSSPropertyID::Invalid)
        return protect(declaration.m_propertySet)->parseDeclaration(value, declaration.cssParserContext());
    if (id == CSSPropertyID::Custom)
        return protect(declaration.m_propertySet)->setCustomProperty(name, value, declaration.cssParserContext(), important);
    return protect(declaration.m_propertySet)->setProperty(id, value, declaration.cssParserContext(), important);
}

CSSOMRemovePropertyResult cssomPropertySetStylePropertiesApplyRemoveProperty(PropertySetCSSStyleProperties& declaration, CSSPropertyID id, const String& propertyName)
{
    CSSOMRemovePropertyResult result;
    result.changed = id != CSSPropertyID::Custom
        ? protect(declaration.m_propertySet)->removeProperty(id, &result.returnText)
        : protect(declaration.m_propertySet)->removeCustomProperty(propertyName, &result.returnText);
    return result;
}

} // namespace WebCore
