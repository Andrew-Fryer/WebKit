// (C) 1999-2003 Lars Knoll (knoll@kde.org)
// Copyright (C) 2004-2026 Apple Inc. All rights reserved.
// Copyright (C) 2011 Research In Motion Limited. All rights reserved.
// Copyright (C) 2013 Intel Corporation. All rights reserved.
//
// This library is free software; you can redistribute it and/or
// modify it under the terms of the GNU Library General Public
// License as published by the Free Software Foundation; either
// version 2 of the License, or (at your option) any later version.
//
// This library is distributed in the hope that it will be useful,
// but WITHOUT ANY WARRANTY; without even the implied warranty of
// MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the GNU
// Library General Public License for more details.
//
// You should have received a copy of the GNU Library General Public License
// along with this library; see the file COPYING.LIB.  If not, write to
// the Free Software Foundation, Inc., 51 Franklin Street, Fifth Floor,
// Boston, MA 02110-1301, USA.

// FIXME: Remove these imports once Swift C++ operator lookup no longer requires modules referenced by unrelated WebCore headers.
#if canImport(JavaScriptCore_Private) // Not a module outside Apple platforms, where the headers are textual.
internal import JavaScriptCore_Private.Cxx.Snippet
internal import JavaScriptCore_Private.Cxx.DOMJITCallDOMGetterSnippet
internal import JavaScriptCore_Private.Cxx.WasmInstanceAnchor
internal import JavaScriptCore_Private.Cxx.WasmCalleeGroup
internal import JavaScriptCore_Private.Cxx.WasmModule
internal import JavaScriptCore_Private.Cxx.WasmModuleDebugInfo
#endif
internal import wtf.Core.Stopwatch

internal import WebCore_Private.Core.CSSOMSwiftInterop

// MARK: - Stack Helpers

private struct ShorthandBitSet: ~Copyable {
    private static var wordCount: Int { 4 } // Covers up to 256 shorthand properties.
    private var words = InlineArray<4, UInt64>(repeating: 0)

    init() { }

    func contains(_ index: Int) -> Bool {
        let wordIndex = index >> 6
        guard wordIndex >= 0 && wordIndex < ShorthandBitSet.wordCount else {
            return false
        }
        return (words[wordIndex] & (1 << (index & 63))) != 0
    }

    mutating func insert(_ index: Int) {
        let wordIndex = index >> 6
        precondition(wordIndex >= 0 && wordIndex < ShorthandBitSet.wordCount)
        words[wordIndex] |= (1 << (index & 63))
    }
}

@inline(always)
private func appendASCIIByte(_ builder: inout WTF.StringBuilder, _ byte: UInt8) {
    var character = WTF.Latin1Character()
    character.value = byte
    builder.append(character)
}

@inline(always)
private func appendColonSpace(_ builder: inout WTF.StringBuilder) {
    let bytes: InlineArray<2, UInt8> = [0x3A, 0x20] // ": "
    WebCore.cssomAppendLatin1(&builder, bytes.span)
}

@inline(always)
private func appendImportantSemicolon(_ builder: inout WTF.StringBuilder) {
    let bytes: InlineArray<12, UInt8> = [0x20, 0x21, 0x69, 0x6D, 0x70, 0x6F, 0x72, 0x74, 0x61, 0x6E, 0x74, 0x3B] // " !important;"
    WebCore.cssomAppendLatin1(&builder, bytes.span)
}

@inline(always)
private func stringValue(_ atom: WTF.AtomString) -> WTF.String {
    var copy = atom
    return copy.releaseString()
}

// MARK: - StyleProperties Shorthand Eligibility

private func canUseShorthandForLonghand(_ shorthandID: WebCore.CSSPropertyID, _ longhandID: WebCore.CSSPropertyID) -> Bool {
    switch shorthandID {
    // We are not yet using the CSSPropertyID::Font shorthand here because our editing code is currently incompatible.
    case .Font:
        return false

    // Avoid legacy shorthands according to https://www.w3.org/TR/css-cascade-5/#legacy-shorthand
    case .PageBreakAfter,
        .PageBreakBefore,
        .PageBreakInside,
        .WebkitBackgroundSize,
        .WebkitBorderRadius,
        .WebkitColumnBreakAfter,
        .WebkitColumnBreakBefore,
        .WebkitColumnBreakInside,
        .WebkitMaskPosition,
        .WebkitPerspective,
        .WebkitTextOrientation:
        return false

    // No other browser currently supports text-decoration-skip, so it's currently more web
    // compatible to avoid collapsing text-decoration-skip-ink, its only longhand.
    case .TextDecorationSkip:
        return false

    // Avoid collapsing width/height into the new `size` shorthand for copy/paste interop
    // with engines and older WebKit that don't support it yet. See csswg-drafts#820.
    // The min-size and max-size shorthands are avoided for the same reason.
    case .Size,
        .MinSize,
        .MaxSize:
        return false

    // FIXME: -webkit-mask is a legacy shorthand but it's used to serialize -webkit-mask-clip,
    // which should be a legacy shorthand of mask-clip, but it's implemented as a longhand.
    case .WebkitMask:
        return longhandID == .WebkitMaskClip

    // FIXME: more mask nonsense.
    case .Mask:
        return longhandID != .MaskComposite && longhandID != .MaskMode && longhandID != .MaskSize

    // FIXME: If font-variant-ligatures is none, this depends on the value of the longhand.
    case .FontVariant,
        // FIXME: These shorthands are avoided for unknown legacy reasons, probably shouldn't be avoided.
        .ColumnRule,
        .Columns,
        .Container,
        .FontSynthesis,
        .GridArea,
        .GridColumn,
        .GridRow,
        .MaskPosition,
        .Offset,
        .TextEmphasis,
        .WebkitTextStroke:
        return false

    default:
        return true
    }
}

@inline(always)
private func isSystemFontShorthand(_ valueID: WebCore.CSSValueID) -> Bool {
    valueID.rawValue >= WebCore.CSSValueID.Caption.rawValue
        && valueID.rawValue <= WebCore.CSSValueID.StatusBar.rawValue
}

// MARK: - StyleProperties Direct Implementations

extension WebCore.StyleProperties {
    @cxx @implementation
    public func getPropertyCSSValue(_ propertyID: WebCore.CSSPropertyID) -> WebCore.CSSOMNullableCSSValue {
        let foundPropertyIndex = self.findPropertyIndex(propertyID)
        if foundPropertyIndex == -1 {
            return WebCore.CSSOMNullableCSSValue()
        }
        let index = UInt32(foundPropertyIndex)
        let valueHandle = WebCore.cssomStylePropertyValueAt(self, index)
        guard let value = valueHandle.get() else {
            return WebCore.CSSOMNullableCSSValue()
        }
        // System fonts are represented as CSSPrimitiveValue for various font subproperties,
        // but these must serialize as the empty string. It might be better to implement this
        // as a special CSSValue type instead of turning them into null here.
        if isSystemFontShorthand(WebCore.valueID(value)) && WebCore.cssomStylePropertyShorthandIDAt(self, index) == .Font {
            return WebCore.CSSOMNullableCSSValue()
        }
        return valueHandle
    }

    @cxx @implementation
    public func getPropertyValue(_ propertyID: WebCore.CSSPropertyID) -> WTF.String {
        if WebCore.isLonghand(propertyID) {
            let valueHandle = getPropertyCSSValue(propertyID)
            guard let value = valueHandle.get() else {
                return WTF.String()
            }
            let defaultContext = WebCore.CSS.SerializationContext()
            return WebCore.serializeLonghandValue(defaultContext, propertyID, value)
        }
        let defaultContext = WebCore.CSS.SerializationContext()
        return cssomSerializeShorthandProperties(defaultContext, self, propertyID)
    }

    @cxx @implementation
    public func propertyIsImportant(_ propertyID: WebCore.CSSPropertyID) -> Bool {
        if WebCore.isLonghand(propertyID) {
            let foundPropertyIndex = self.findPropertyIndex(propertyID)
            if foundPropertyIndex != -1 {
                return WebCore.cssomStylePropertyHeaderAt(self, UInt32(foundPropertyIndex)).isImportant
            }
            return false
        }

        let shorthand = WebCore.CSSOMShorthand(id: propertyID)
        let props: Span<WebCore.CSSPropertyID> = shorthand.properties()
        let length = props.count
        assert(length > 0)
        for index in 0..<length {
            let longhand = props[index]
            let foundPropertyIndex = self.findPropertyIndex(longhand)
            if foundPropertyIndex == -1 || !WebCore.cssomStylePropertyHeaderAt(self, UInt32(foundPropertyIndex)).isImportant {
                return false
            }
        }
        return true
    }

    @cxx @implementation
    public func getPropertyShorthand(_ propertyID: WebCore.CSSPropertyID) -> WTF.String {
        let foundPropertyIndex = self.findPropertyIndex(propertyID)
        if foundPropertyIndex == -1 {
            return WTF.String()
        }
        return WebCore.cssomName(self, WebCore.cssomStylePropertyShorthandIDAt(self, UInt32(foundPropertyIndex)).rawValue, 2)
    }

    @cxx @implementation
    public func isPropertyImplicit(_ propertyID: WebCore.CSSPropertyID) -> Bool {
        let foundPropertyIndex = self.findPropertyIndex(propertyID)
        if foundPropertyIndex == -1 {
            return false
        }
        return WebCore.cssomStylePropertyHeaderAt(self, UInt32(foundPropertyIndex)).isImplicit
    }

    @cxx @implementation
    public func asTextSwift(_ context: WebCore.CSS.SerializationContext) -> WTF.String {
        cssomStylePropertiesAsText(self, context)
    }

    @cxx @implementation
    public func serializeShorthandValueSwift(
        _ context: WebCore.CSS.SerializationContext,
        _ propertyID: WebCore.CSSPropertyID
    ) -> WTF.String {
        cssomSerializeShorthandProperties(context, self, propertyID)
    }
}

// MARK: - StyleProperties Internal Serialization

/// Serializes `properties` as CSS declaration text using `context`.
/// `context` is the caller's const `CSS::SerializationContext` reference, accessed synchronously
/// with no escape.
internal func cssomStylePropertiesAsText(
    _ properties: borrowing WebCore.StyleProperties,
    _ context: WebCore.CSS.SerializationContext
) -> WTF.String {
    var result = WTF.StringBuilder()

    let firstShorthand = Int(WebCore.firstShorthandProperty.rawValue)
    let shorthandCount = Int(WebCore.lastShorthandProperty.rawValue) - firstShorthand + 1
    assert(shorthandCount <= 256)
    var shorthandPropertyUsed = ShorthandBitSet()
    var shorthandPropertyAppeared = ShorthandBitSet()

    let count = properties.propertyCount()
    var numDecls: UInt32 = 0

    for index in 0..<count {
        let header = WebCore.cssomStylePropertyHeaderAt(properties, index)
        var propertyID = header.id
        var value = WTF.String()
        var alreadyUsedShorthand = false

        if header.isShorthandSubstitution {
            let valueHandle = WebCore.cssomStylePropertyValueAt(properties, index)
            guard let propertyValue = valueHandle.get() else {
                continue
            }
            let substitutionShorthand = WebCore.cssomShorthandSubstitutionPropertyID(propertyValue)
            if substitutionShorthand != WebCore.CSSPropertyID.Invalid {
                let shorthandPropertyIndex = Int(substitutionShorthand.rawValue) - firstShorthand
                assert(shorthandPropertyIndex >= 0 && shorthandPropertyIndex < shorthandCount)
                if shorthandPropertyUsed.contains(shorthandPropertyIndex) {
                    alreadyUsedShorthand = true
                } else if !shorthandPropertyAppeared.contains(shorthandPropertyIndex) {
                    shorthandPropertyAppeared.insert(shorthandPropertyIndex)
                    value = cssomSerializeShorthandProperties(context, properties, substitutionShorthand)
                    if !value.isNull() {
                        propertyID = substitutionShorthand
                        shorthandPropertyUsed.insert(shorthandPropertyIndex)
                    }
                }
            }
        } else {
            let matching = WebCore.cssomMatchingShorthands(propertyID)
            for matchIndex in 0..<matching.count {
                let shorthandPropertyID = matching.at(matchIndex)
                guard canUseShorthandForLonghand(shorthandPropertyID, propertyID) else {
                    continue
                }
                let shorthandPropertyIndex = Int(shorthandPropertyID.rawValue) - firstShorthand
                assert(shorthandPropertyIndex >= 0 && shorthandPropertyIndex < shorthandCount)
                if shorthandPropertyUsed.contains(shorthandPropertyIndex) {
                    alreadyUsedShorthand = true
                    break
                }
                if shorthandPropertyAppeared.contains(shorthandPropertyIndex) {
                    continue
                }
                shorthandPropertyAppeared.insert(shorthandPropertyIndex)

                value = cssomSerializeShorthandProperties(context, properties, shorthandPropertyID)
                if !value.isNull() {
                    propertyID = shorthandPropertyID
                    shorthandPropertyUsed.insert(shorthandPropertyIndex)
                    break
                }
            }
        }
        if alreadyUsedShorthand {
            continue
        }

        if value.isNull() {
            let valueHandle = WebCore.cssomStylePropertyValueAt(properties, index)
            guard let propertyValue = valueHandle.get() else {
                continue
            }
            value = WebCore.serializeLonghandValue(context, propertyID, propertyValue)
        }

        if numDecls > 0 {
            appendASCIIByte(&result, 0x20) // ' '
        }
        // bounded by property count (UInt32); avoids overflow trap in declaration loop.
        numDecls &+= 1

        if propertyID == .Custom {
            if let customValue = WebCore.cssomStylePropertyValueAt(properties, index).get() {
                let customName = stringValue(WebCore.cssomCustomPropertyName(customValue))
                result.append(cssomSerializeIdentifier(customName))
            }
        } else if propertyID == .PageSize {
            // `page-size` is stored under its own id but exposed to authors as `size`.
            result.append(WebCore.cssomName(properties, WebCore.CSSPropertyID.Size.rawValue, 2))
        } else {
            result.append(WebCore.cssomName(properties, propertyID.rawValue, 2))
        }

        appendColonSpace(&result)
        result.append(value)
        if header.isImportant {
            appendImportantSemicolon(&result)
        } else {
            appendASCIIByte(&result, 0x3B) // ';'
        }
    }

    return WebCore.cssomStringOf(&result)
}
