/*
 * Copyright (C) 2018-2026 Apple Inc. All rights reserved.
 * Copyright (C) 2022 Igalia S.L.
 * Copyright (C) 2026 Samuel Weinig <sam@webkit.org>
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
 * BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY,
 * OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
 * SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
 * INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
 * CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
 * ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF
 * THE POSSIBILITY OF SUCH DAMAGE.
 */

#include "config.h"

#include "CSSAppleColorFilterValue.h"
#include "CSSBorderImageSourceValue.h"
#include "CSSBoxShadowPropertyValue.h"
#include "CSSClipValue.h"
#include "CSSContentValue.h"
#include "CSSCustomIdentValue.h"
#include "CSSCustomPropertyValue.h"
#include "CSSEasingFunctionValue.h"
#include "CSSFilterValue.h"
#include "CSSFontPaletteValue.h"
#include "CSSGridLineValue.h"
#include "CSSGridTemplateListValue.h"
#include "CSSGridTrackSizesValue.h"
#include "CSSImageValue.h"
#include "CSSKeywordValue.h"
#include "CSSMaskBorderSourceValue.h"
#include "CSSNumericFactory.h"
#include "CSSParser.h"
#include "CSSPrimitiveValue.h"
#include "CSSProperty.h"
#include "CSSPropertyParser.h"
#include "CSSQuotesValue.h"
#include "CSSSerializationContext.h"
#include "CSSShorthandSubstitutionValue.h"
#include "CSSStyleImageValue.h"
#include "CSSSubstitutionValue.h"
#include "CSSTextShadowPropertyValue.h"
#include "CSSTokenizer.h"
#include "CSSTransformListValue.h"
#include "CSSTypedOMSwiftBridge.h"
#include "CSSValueList.h"
#include "CSSVariableData.h"
#include "DOMCSSNamespace.h"
#include "MutableStyleProperties.h"
#include "PaintWorkletGlobalScope.h"
#include "Settings.h"
#include "StylePropertiesInlines.h"
#include "StylePropertyShorthand.h"
#include "WebCore-Swift.h"
#include <wtf/TZoneMallocInlines.h>
#include <wtf/text/StringBuilder.h>

namespace WebCore {

DEFINE_ALLOCATOR_WITH_HEAP_IDENTIFIER(CSSNumericFactory);
WTF_MAKE_TZONE_ALLOCATED_IMPL(CSSStyleValue);
WTF_MAKE_TZONE_ALLOCATED_IMPL(CSSOMKeywordValue);

// MARK: - Core Style Values

CSSNumericFactory* CSSNumericFactory::from(DOMCSSNamespace& css)
{
    auto* supplement = downcast<CSSNumericFactory>(Supplement<DOMCSSNamespace>::from(&css, supplementName()));
    if (!supplement) {
        auto newSupplement = makeUnique<CSSNumericFactory>(css);
        supplement = newSupplement.get();
        provideTo(&css, supplementName(), WTF::move(newSupplement));
    }
    return supplement;
}

ExceptionOr<Ref<CSSStyleValue>> CSSStyleValue::parse(Document& document, const AtomString& property, const String& cssText)
{
    return cssTypedOMUnwrap<CSSStyleValue>(WebCore::cssTypedOMStyleValueParse(&document, AtomString { property }, String { cssText }));
}

ExceptionOr<Vector<Ref<CSSStyleValue>>> CSSStyleValue::parseAll(Document& document, const AtomString& property, const String& cssText)
{
    return cssTypedOMUnwrap<Vector<Ref<CSSStyleValue>>>(WebCore::cssTypedOMParseStyleValue(&document, AtomString { property }, String { cssText }, true));
}

Ref<CSSStyleValue> CSSStyleValue::create(RefPtr<CSSValue>&& cssValue, AssociatedProperty&& associatedProperty)
{
    return adoptRef(*new CSSStyleValue(WTF::move(cssValue), WTF::move(associatedProperty)));
}

CSSStyleValue::CSSStyleValue(RefPtr<CSSValue>&& cssValue, std::optional<AssociatedProperty>&& associatedProperty)
    : m_associatedProperty(WTF::move(associatedProperty))
    , m_propertyValue(WTF::move(cssValue))
{
}

void CSSStyleValue::serialize(StringBuilder& builder, OptionSet<SerializationArguments>) const
{
    if (m_propertyValue)
        builder.append(m_propertyValue->cssText(CSS::defaultSerializationContext()));
}

String CSSStyleValue::toString() const
{
    StringBuilder builder;
    serialize(builder);
    return builder.toString();
}

RefPtr<CSSValue> CSSStyleValue::toCSSValueWithProperty(CSSPropertyID propertyID) const
{
    if (m_associatedProperty && *m_associatedProperty != propertyID)
        return nullptr;
    return toCSSValue();
}

CSSStyleValue::~CSSStyleValue() = default;

Ref<CSSOMKeywordValue> CSSOMKeywordValue::createUnchecked(const String& value)
{
    return adoptRef(*new CSSOMKeywordValue(value));
}

Ref<CSSOMKeywordValue> CSSOMKeywordValue::rectifyKeywordish(CSSOMKeywordish&& keywordish)
{
    return WTF::switchOn(WTF::move(keywordish),
        [](String&& string) {
            return adoptRef(*new CSSOMKeywordValue(string));
        },
        [](Ref<CSSOMKeywordValue>&& value) {
            return value;
        }
    );
}

ExceptionOr<Ref<CSSOMKeywordValue>> CSSOMKeywordValue::reifyValue(Document& document, const CSSValue& cssValue)
{
    RefPtr keywordValue = dynamicDowncast<CSSKeywordValue>(cssValue);
    if (!keywordValue)
        return Exception { ExceptionCode::TypeError };
    return reifyValue(document, *keywordValue);
}

Ref<CSSOMKeywordValue> CSSOMKeywordValue::reifyValue(Document&, const CSSKeywordValue& keywordValue)
{
    return rectifyKeywordish(nameLiteralForSerialization(keywordValue.valueID()));
}

ExceptionOr<Ref<CSSOMKeywordValue>> CSSOMKeywordValue::create(const String& value)
{
    if (value.isEmpty())
        return Exception { ExceptionCode::TypeError };

    return adoptRef(*new CSSOMKeywordValue(value));
}

ExceptionOr<void> CSSOMKeywordValue::setValue(const String& value)
{
    if (value.isEmpty())
        return Exception { ExceptionCode::TypeError };

    m_value = value;
    return { };
}

RefPtr<CSSValue> CSSOMKeywordValue::toCSSValue() const
{
    auto keyword = cssValueKeywordID(m_value);
    if (keyword == CSSValueID::Invalid)
        return CSSCustomIdentValue::create(CSS::CustomIdent { AtomString { m_value } });
    return CSSKeywordValue::create(CSS::Keyword { keyword });
}

void CSSOMKeywordValue::serialize(StringBuilder& builder, OptionSet<SerializationArguments>) const
{
    builder.append(WebCore::cssTypedOMKeywordSerialize(String { m_value }));
}

// MARK: - CSSValue Leaf Reification (Project-Header Boundary)

template<CSS::Numeric T>
static ExceptionOr<Ref<CSSStyleValue>> reifyValue(const T& numeric)
{
    return WTF::switchOn(numeric,
        [&](const typename T::Calc& calc) -> ExceptionOr<Ref<CSSStyleValue>> {
            auto result = CSSNumericValue::reifyMathExpression(calc);
            if (result.hasException())
                return result.releaseException();
            return upcast<CSSStyleValue>(result.releaseReturnValue());
        },
        [&](const typename T::Raw& raw) -> ExceptionOr<Ref<CSSStyleValue>> {
            // Integer is special cased to resolved the same as <number>.
            if constexpr (T::category == CSS::Category::Integer)
                return upcast<CSSStyleValue>(CSSUnitValue::create(raw.value, CSSUnitType::Number));
            else
                return upcast<CSSStyleValue>(CSSUnitValue::create(raw.value, toCSSUnitType(raw.unit)));
        }
    );
}

static ExceptionOr<Ref<CSSStyleValue>> reifyValue(const CSSPrimitiveValue& primitiveValue)
{
    return WTF::switchOn(primitiveValue,
        [&](const CSSPrimitiveValue::Calc& calc) -> ExceptionOr<Ref<CSSStyleValue>> {
            auto result = CSSNumericValue::reifyMathExpression(calc);
            if (result.hasException())
                return result.releaseException();
            return upcast<CSSStyleValue>(result.releaseReturnValue());
        },
        [&](const CSSPrimitiveValue::Raw& raw) -> ExceptionOr<Ref<CSSStyleValue>> {
            // Integer is special cased to resolved the same as <number>.
            if (raw.unit == CSSUnitType::Integer)
                return upcast<CSSStyleValue>(CSSUnitValue::create(raw.value, CSSUnitType::Number));
            return upcast<CSSStyleValue>(CSSUnitValue::create(raw.value, raw.unit));
        }
    );
}

static ExceptionOr<Ref<CSSStyleValue>> reifyValue(CSSValueID keyword)
{
    return upcast<CSSStyleValue>(CSSOMKeywordValue::rectifyKeywordish(nameLiteralForSerialization(keyword)));
}

static ExceptionOr<Ref<CSSStyleValue>> reifyValue(CSS::Keyword keyword)
{
    return WebCore::reifyValue(keyword.value);
}

static ExceptionOr<Ref<CSSStyleValue>> reifyValue(CSS::SpecificKeyword auto const& keyword)
{
    return WebCore::reifyValue(keyword.value);
}

static ExceptionOr<Ref<CSSStyleValue>> reifyValue(const CSS::CustomIdent& customIdent)
{
    return upcast<CSSStyleValue>(CSSOMKeywordValue::rectifyKeywordish(CSS::serializationForCSS(CSS::defaultSerializationContext(), customIdent)));
}

static ExceptionOr<Ref<CSSStyleValue>> reifyValue(Document& document, const CSSValue& cssValue, AssociatedProperty&& associatedProperty)
{
    if (RefPtr primitiveValue = dynamicDowncast<CSSPrimitiveValue>(cssValue))
        return WebCore::reifyValue(*primitiveValue);
    if (RefPtr keywordValue = dynamicDowncast<CSSKeywordValue>(cssValue))
        return WebCore::reifyValue(keywordValue->keyword());
    if (RefPtr customIdentValue = dynamicDowncast<CSSCustomIdentValue>(cssValue))
        return WebCore::reifyValue(customIdentValue->customIdent());
    if (RefPtr imageValue = dynamicDowncast<CSSImageValue>(cssValue))
        return Ref<CSSStyleValue> { CSSStyleImageValue::create(const_cast<CSSImageValue&>(*imageValue), document) };
    if (RefPtr referenceValue = dynamicDowncast<CSSSubstitutionValue>(cssValue))
        return Ref<CSSStyleValue> { CSSUnparsedValue::create(referenceValue->data().tokenRange()) };
    if (RefPtr substitutionValue = dynamicDowncast<CSSShorthandSubstitutionValue>(cssValue))
        return Ref<CSSStyleValue> { CSSUnparsedValue::create(substitutionValue->shorthandValue().data().tokenRange()) };
    if (RefPtr customPropertyValue = dynamicDowncast<CSSCustomPropertyValue>(cssValue)) {
        return WTF::switchOn(customPropertyValue->value(),
            [&](const Ref<CSSSubstitutionValue>& value) {
                return reifyValue(document, value, WTF::move(associatedProperty));
            },
            [&](const Ref<CSSVariableData>& value) {
                return reifyValue(document, CSSSubstitutionValue::create(value.copyRef()), WTF::move(associatedProperty));
            },
            [&](const CSSWideKeyword&) {
                return ExceptionOr<Ref<CSSStyleValue>> { CSSStyleValue::create(Ref(const_cast<CSSValue&>(cssValue)), WTF::move(associatedProperty)) };
            }
        );
    } else if (RefPtr transformList = dynamicDowncast<CSSTransformListValue>(cssValue)) {
        auto transformValue = CSSTransformValue::create(transformList.releaseNonNull(), document);
        if (transformValue.hasException())
            return transformValue.releaseException();
        return Ref<CSSStyleValue> { transformValue.releaseReturnValue() };
    } else if (RefPtr property = dynamicDowncast<CSSContentValue>(cssValue)) {
        return WTF::switchOn(property->content(),
            [&](CSS::SpecificKeyword auto const& keyword) -> ExceptionOr<Ref<CSSStyleValue>> {
                return WebCore::reifyValue(keyword);
            },
            [&](const auto&) -> ExceptionOr<Ref<CSSStyleValue>> {
                return CSSStyleValue::create(Ref(const_cast<CSSValue&>(cssValue)), WTF::move(associatedProperty));
            }
        );
    } else if (RefPtr property = dynamicDowncast<CSSQuotesValue>(cssValue)) {
        return WTF::switchOn(property->quotes(),
            [&](CSS::SpecificKeyword auto const& keyword) -> ExceptionOr<Ref<CSSStyleValue>> {
                return WebCore::reifyValue(keyword);
            },
            [&](const auto&) -> ExceptionOr<Ref<CSSStyleValue>> {
                return CSSStyleValue::create(Ref(const_cast<CSSValue&>(cssValue)), WTF::move(associatedProperty));
            }
        );
    } else if (RefPtr property = dynamicDowncast<CSSFilterValue>(cssValue)) {
        return WTF::switchOn(property->filter(),
            [&](CSS::Keyword::None keyword) -> ExceptionOr<Ref<CSSStyleValue>> {
                return WebCore::reifyValue(keyword);
            },
            [&](const auto&) -> ExceptionOr<Ref<CSSStyleValue>> {
                return CSSStyleValue::create(Ref(const_cast<CSSValue&>(cssValue)), WTF::move(associatedProperty));
            }
        );
    } else if (RefPtr property = dynamicDowncast<CSSAppleColorFilterValue>(cssValue)) {
        return WTF::switchOn(property->filter(),
            [&](CSS::Keyword::None keyword) -> ExceptionOr<Ref<CSSStyleValue>> {
                return WebCore::reifyValue(keyword);
            },
            [&](const auto&) -> ExceptionOr<Ref<CSSStyleValue>> {
                return CSSStyleValue::create(Ref(const_cast<CSSValue&>(cssValue)), WTF::move(associatedProperty));
            }
        );
    } else if (RefPtr property = dynamicDowncast<CSSBoxShadowPropertyValue>(cssValue)) {
        return WTF::switchOn(property->shadow(),
            [&](CSS::Keyword::None keyword) -> ExceptionOr<Ref<CSSStyleValue>> {
                return WebCore::reifyValue(keyword);
            },
            [&](const auto&) -> ExceptionOr<Ref<CSSStyleValue>> {
                return CSSStyleValue::create(Ref(const_cast<CSSValue&>(cssValue)), WTF::move(associatedProperty));
            }
        );
    } else if (RefPtr property = dynamicDowncast<CSSTextShadowPropertyValue>(cssValue)) {
        return WTF::switchOn(property->shadow(),
            [&](CSS::Keyword::None keyword) -> ExceptionOr<Ref<CSSStyleValue>> {
                return WebCore::reifyValue(keyword);
            },
            [&](const auto&) -> ExceptionOr<Ref<CSSStyleValue>> {
                return CSSStyleValue::create(Ref(const_cast<CSSValue&>(cssValue)), WTF::move(associatedProperty));
            }
        );
    } else if (RefPtr property = dynamicDowncast<CSSEasingFunctionValue>(cssValue)) {
        return WTF::switchOn(property->easingFunction(),
            [&](CSS::SpecificKeyword auto const& keyword) -> ExceptionOr<Ref<CSSStyleValue>> {
                return WebCore::reifyValue(keyword);
            },
            [&](const auto&) -> ExceptionOr<Ref<CSSStyleValue>> {
                return CSSStyleValue::create(Ref(const_cast<CSSValue&>(cssValue)), WTF::move(associatedProperty));
            }
        );
    } else if (RefPtr property = dynamicDowncast<CSSGridLineValue>(cssValue)) {
        return WTF::switchOn(property->line(),
            [&](CSS::Keyword::Auto keyword) -> ExceptionOr<Ref<CSSStyleValue>> {
                return WebCore::reifyValue(keyword);
            },
            [&](const CSS::CustomIdent& customIdent) -> ExceptionOr<Ref<CSSStyleValue>> {
                return WebCore::reifyValue(customIdent);
            },
            [&](const auto&) -> ExceptionOr<Ref<CSSStyleValue>> {
                return CSSStyleValue::create(Ref(const_cast<CSSValue&>(cssValue)), WTF::move(associatedProperty));
            }
        );
    } else if (RefPtr property = dynamicDowncast<CSSGridTemplateListValue>(cssValue)) {
        return WTF::switchOn(property->list(),
            [&](CSS::Keyword::None keyword) -> ExceptionOr<Ref<CSSStyleValue>> {
                return WebCore::reifyValue(keyword);
            },
            [&](const CSS::GridTrackList& trackList) -> ExceptionOr<Ref<CSSStyleValue>> {
                if (trackList.size() == 1) {
                    return WTF::switchOn(trackList[0],
                        [&](const CSS::GridLineNames&) -> ExceptionOr<Ref<CSSStyleValue>> {
                            return CSSStyleValue::create(Ref(const_cast<CSSValue&>(cssValue)), WTF::move(associatedProperty));
                        },
                        [&](const CSS::GridTrackSize& trackSize) -> ExceptionOr<Ref<CSSStyleValue>> {
                            return WTF::switchOn(trackSize,
                                [&](const CSS::GridTrackBreadth& breadth) -> ExceptionOr<Ref<CSSStyleValue>> {
                                    return WTF::switchOn(breadth,
                                        [&](const auto& value) -> ExceptionOr<Ref<CSSStyleValue>> {
                                            return WebCore::reifyValue(value);
                                        }
                                    );
                                },
                                [&](const CSS::GridMinMaxFunction&) -> ExceptionOr<Ref<CSSStyleValue>> {
                                    return CSSStyleValue::create(Ref(const_cast<CSSValue&>(cssValue)), WTF::move(associatedProperty));
                                },
                                [&](const CSS::GridFitContentFunction&) -> ExceptionOr<Ref<CSSStyleValue>> {
                                    return CSSStyleValue::create(Ref(const_cast<CSSValue&>(cssValue)), WTF::move(associatedProperty));
                                }
                            );
                        },
                        [&](const CSS::GridTrackRepeatFunction&) -> ExceptionOr<Ref<CSSStyleValue>> {
                            return CSSStyleValue::create(Ref(const_cast<CSSValue&>(cssValue)), WTF::move(associatedProperty));
                        }
                    );
                }
                return CSSStyleValue::create(Ref(const_cast<CSSValue&>(cssValue)), WTF::move(associatedProperty));
            },
            [&](const auto&) -> ExceptionOr<Ref<CSSStyleValue>> {
                return CSSStyleValue::create(Ref(const_cast<CSSValue&>(cssValue)), WTF::move(associatedProperty));
            }
        );
    } else if (RefPtr property = dynamicDowncast<CSSGridTrackSizesValue>(cssValue)) {
        if (property->list().size() == 1) {
            return WTF::switchOn(property->list()[0],
                [&](const CSS::GridTrackBreadth& breadth) -> ExceptionOr<Ref<CSSStyleValue>> {
                    return WTF::switchOn(breadth,
                        [&](const auto& value) -> ExceptionOr<Ref<CSSStyleValue>> {
                            return WebCore::reifyValue(value);
                        }
                    );
                },
                [&](const CSS::GridMinMaxFunction&) -> ExceptionOr<Ref<CSSStyleValue>> {
                    return CSSStyleValue::create(Ref(const_cast<CSSValue&>(cssValue)), WTF::move(associatedProperty));
                },
                [&](const CSS::GridFitContentFunction&) -> ExceptionOr<Ref<CSSStyleValue>> {
                    return CSSStyleValue::create(Ref(const_cast<CSSValue&>(cssValue)), WTF::move(associatedProperty));
                }
            );
        }
        return CSSStyleValue::create(Ref(const_cast<CSSValue&>(cssValue)), WTF::move(associatedProperty));
    } else if (RefPtr property = dynamicDowncast<CSSBorderImageSourceValue>(cssValue)) {
        return WTF::switchOn(property->source(),
            [&](CSS::Keyword::None keyword) -> ExceptionOr<Ref<CSSStyleValue>> {
                return WebCore::reifyValue(keyword);
            },
            [&](const CSS::ImageWrapper& imageWrapper) -> ExceptionOr<Ref<CSSStyleValue>> {
                return reifyValue(document, imageWrapper.value, WTF::move(associatedProperty));
            }
        );
    } else if (RefPtr property = dynamicDowncast<CSSMaskBorderSourceValue>(cssValue)) {
        return WTF::switchOn(property->source(),
            [&](CSS::Keyword::None keyword) -> ExceptionOr<Ref<CSSStyleValue>> {
                return WebCore::reifyValue(keyword);
            },
            [&](const CSS::ImageWrapper& imageWrapper) -> ExceptionOr<Ref<CSSStyleValue>> {
                return reifyValue(document, imageWrapper.value, WTF::move(associatedProperty));
            }
        );
    } else if (RefPtr property = dynamicDowncast<CSSClipValue>(cssValue)) {
        return WTF::switchOn(property->clip(),
            [&](CSS::Keyword::Auto keyword) -> ExceptionOr<Ref<CSSStyleValue>> {
                return WebCore::reifyValue(keyword);
            },
            [&](const CSS::ClipRect&) -> ExceptionOr<Ref<CSSStyleValue>> {
                return CSSStyleValue::create(Ref(const_cast<CSSValue&>(cssValue)), WTF::move(associatedProperty));
            }
        );
    } else if (RefPtr property = dynamicDowncast<CSSFontPaletteValue>(cssValue)) {
        return WTF::switchOn(property->fontPalette(),
            [&]<CSSValueID Id>(const Constant<Id>& keyword) -> ExceptionOr<Ref<CSSStyleValue>> {
                return WebCore::reifyValue(keyword);
            },
            [&](const CSS::CustomIdent& customIdent) -> ExceptionOr<Ref<CSSStyleValue>> {
                return WebCore::reifyValue(customIdent);
            },
            [&](const CSS::FontPaletteMixFunction&) -> ExceptionOr<Ref<CSSStyleValue>> {
                return CSSStyleValue::create(Ref(const_cast<CSSValue&>(cssValue)), WTF::move(associatedProperty));
            }
        );
    }

    return CSSStyleValue::create(Ref(const_cast<CSSValue&>(cssValue)), WTF::move(associatedProperty));
}

CSSTypedOMResult cssTypedOMReifyCSSValueLeaf(Document& document, CSSValue& cssValue, CSSPropertyID propertyID, AtomString customName, bool unitOnly)
{
    auto r = (unitOnly && (!is<CSSPrimitiveValue>(cssValue) || downcast<CSSPrimitiveValue>(cssValue).isCalculated())) ? ExceptionOr<Ref<CSSStyleValue>> { Exception { ExceptionCode::TypeError } } : reifyValue(document, cssValue, propertyID == CSSPropertyID::Invalid ? AssociatedProperty { WTF::move(customName) } : AssociatedProperty { propertyID });
    return r.hasException() ? CSSTypedOMResult { nullptr, nullptr, nullptr, { }, { }, r.exception().message(), static_cast<uint8_t>(r.exception().code()), true } : CSSTypedOMResult { r.returnValue().copyRef(), dynamicDowncast<CSSNumericValue>(r.returnValue().ptr()), nullptr, { }, { }, { }, 0, false };
}

// MARK: - StylePropertyMap Bridge & Subclasses

static CSSTypedOMResult packStyleValueOrStringList(FixedVector<Variant<Ref<CSSStyleValue>, String>>&& values)
{
    CSSTypedOMResult out;
    out.texts.items.reserveInitialCapacity(values.size());
    out.values.items.reserveInitialCapacity(values.size());
    for (auto& entry : values) {
        auto* v = std::get_if<Ref<CSSStyleValue>>(&entry);
        out.texts.items.append(v ? (v->get().associatedProperty() ? v->get().associatedProperty()->nameString().string() : String { }) : WTF::move(std::get<String>(entry)));
        out.values.append(v ? RefPtr<CSSStyleValue> { WTF::move(*v) } : nullptr);
    }
    return out;
}

CSSTypedOMCSSValueRef cssTypedOMParseKnownCSSValue(Document& document, CSSPropertyID propertyID, String cssText, String& shorthandOut, bool& okOut)
{
    auto styleDeclaration = MutableStyleProperties::create();
    okOut = CSSParser::parseValue(styleDeclaration, propertyID, cssText, IsImportant::Yes, { document }) != CSSParser::ParseResult::Error;
    if (okOut && isShorthand(propertyID))
        shorthandOut = styleDeclaration->getPropertyValue(propertyID);
    return (okOut && !isShorthand(propertyID)) ? styleDeclaration->getPropertyCSSValue(propertyID) : nullptr;
}

CSSTypedOMStyleValueRef cssTypedOMMakeTokenizedStyleValue(Document& document, String cssText, CSSPropertyID propertyID, bool asUnparsed)
{
    CSSTokenizer tokenizer(cssText);
    return asUnparsed ? RefPtr<CSSStyleValue> { CSSUnparsedValue::create(tokenizer.tokenRange()) } : CSSStyleValue::create(CSSSubstitutionValue::create(tokenizer.tokenRange(), { }, { document }), propertyID);
}

CSSPropertyID cssTypedOMLookupProperty(String property, CSSPropertyID existingID, const Document& document, bool checkExposed, uint8_t& flagsOut, AtomString& nameOut)
{
    auto id = existingID == CSSPropertyID::Invalid ? cssPropertyID(property) : existingID;
    if (id == CSSPropertyID::Invalid || (checkExposed && !isExposed(id, Ref { document.settings() }.get())))
        return CSSPropertyID::Invalid;
    flagsOut = (isShorthand(id) ? 1 : 0) | (CSSProperty::isListValuedProperty(id) ? 2 : 0);
    nameOut = nameString(id);
    return id;
}

uint8_t cssTypedOMCommitCSSValues(StylePropertyMap& map, Document& document, CSSPropertyID propertyID, AtomString customName, const CSSTypedOMCSSValueList& values, bool forceList)
{
    if (propertyID == CSSPropertyID::Invalid) {
        if (values.items.isEmpty() || !is<CSSSubstitutionValue>(values.items[0]))
            return 1;
        map.setCustomProperty(document, customName, downcast<CSSSubstitutionValue>(values.items[0].copyRef()));
        return 0;
    }
    RefPtr<CSSValue> value = (!forceList && values.items.size() == 1) ? RefPtr<CSSValue> { values.items[0].copyRef() } : (forceList || !values.items.isEmpty()) ? RefPtr<CSSValue> { CSSValueList::create(CSSProperty::listValuedPropertySeparator(propertyID), CSSValueListBuilder { values.items }) } : nullptr;
    return !value ? 1 : (is<CSSPrimitiveValue>(*value) && downcast<CSSPrimitiveValue>(*value).isNumberOrInteger() && !CSSProperty::allowsNumberOrIntegerInput(propertyID)) ? 2 : map.setProperty(propertyID, value.releaseNonNull()) ? 0 : 1;
}

StylePropertyMapReadOnly::Iterator::Iterator(StylePropertyMapReadOnly& map, ScriptExecutionContext* context)
    : m_values(map.entries(context))
{
}

std::optional<StylePropertyMapReadOnly::StylePropertyMapEntry> StylePropertyMapReadOnly::Iterator::next()
{
    if (m_index >= m_values.size())
        return std::nullopt;
    return m_values[m_index++];
}

RefPtr<CSSStyleValue> StylePropertyMapReadOnly::reifyValue(Document& document, RefPtr<CSSValue>&& value, CSSPropertyID propertyID)
{
    return WebCore::cssTypedOMReifyEntry(&document, propertyID, nullAtom(), WTF::move(value), true).value;
}

Vector<RefPtr<CSSStyleValue>> StylePropertyMapReadOnly::reifyValueToVector(Document& document, RefPtr<CSSValue>&& value, CSSPropertyID propertyID)
{
    return WebCore::cssTypedOMReifyEntry(&document, propertyID, nullAtom(), WTF::move(value), false).values.items;
}

Vector<RefPtr<CSSStyleValue>> StylePropertyMapReadOnly::reifyValueToVector(Document& document, RefPtr<CSSValue>&& value, AtomString&& customPropertyName)
{
    return WebCore::cssTypedOMReifyEntry(&document, CSSPropertyID::Custom, WTF::move(customPropertyName), WTF::move(value), false).values.items;
}

MainThreadStylePropertyMapReadOnly::MainThreadStylePropertyMapReadOnly() = default;

Document* MainThreadStylePropertyMapReadOnly::documentFromContext(ScriptExecutionContext& context)
{
    ASSERT(isMainThread());
    if (RefPtr paintWorklet = dynamicDowncast<PaintWorkletGlobalScope>(context))
        return paintWorklet->responsibleDocument();
    return &downcast<Document>(context);
}

ExceptionOr<MainThreadStylePropertyMapReadOnly::CSSStyleValueOrUndefined> MainThreadStylePropertyMapReadOnly::get(ScriptExecutionContext& context, const AtomString& property) const
{
    RefPtr document = documentFromContext(context);
    return document ? cssTypedOMUnwrap<CSSStyleValueOrUndefined>(getSwift(document.get(), AtomString { property }, false)) : ExceptionOr<CSSStyleValueOrUndefined> { std::monostate { } };
}

ExceptionOr<Vector<RefPtr<CSSStyleValue>>> MainThreadStylePropertyMapReadOnly::getAll(ScriptExecutionContext& context, const AtomString& property) const
{
    RefPtr document = documentFromContext(context);
    return document ? cssTypedOMUnwrap<Vector<RefPtr<CSSStyleValue>>>(getSwift(document.get(), AtomString { property }, true)) : ExceptionOr<Vector<RefPtr<CSSStyleValue>>> { Vector<RefPtr<CSSStyleValue>> { } };
}

ExceptionOr<bool> MainThreadStylePropertyMapReadOnly::has(ScriptExecutionContext& context, const AtomString& property) const
{
    auto result = get(context, property);
    if (result.hasException())
        return result.releaseException();
    return !std::holds_alternative<std::monostate>(result.returnValue());
}

ExceptionOr<void> StylePropertyMap::set(Document& document, const AtomString& property, FixedVector<Variant<Ref<CSSStyleValue>, String>>&& values)
{
    return cssTypedOMUnwrap(WebCore::cssTypedOMPropertyMapMutate(this, &document, AtomString { property }, packStyleValueOrStringList(WTF::move(values)), false));
}

ExceptionOr<void> StylePropertyMap::append(Document& document, const AtomString& property, FixedVector<Variant<Ref<CSSStyleValue>, String>>&& values)
{
    return cssTypedOMUnwrap(WebCore::cssTypedOMPropertyMapMutate(this, &document, AtomString { property }, packStyleValueOrStringList(WTF::move(values)), true));
}

ExceptionOr<void> StylePropertyMap::remove(Document& document, const AtomString& property)
{
    return cssTypedOMUnwrap(WebCore::cssTypedOMPropertyMapRemove(this, &document, AtomString { property }));
}

} // namespace WebCore
