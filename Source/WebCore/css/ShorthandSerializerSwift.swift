// Copyright (C) 2023, 2026 Apple Inc. All rights reserved.
// Copyright (C) 2026 Samuel Weinig <sam@webkit.org>
//
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions
// are met:
// 1.  Redistributions of source code must retain the above copyright
//     notice, this list of conditions and the following disclaimer.
// 2.  Redistributions in binary form must reproduce the above copyright
//     notice, this list of conditions and the following disclaimer in the
//     documentation and/or other materials provided with the distribution.
//
// THIS SOFTWARE IS PROVIDED BY APPLE INC. AND ITS CONTRIBUTORS ``AS IS'' AND ANY
// EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE IMPLIED
// WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
// DISCLAIMED. IN NO EVENT SHALL APPLE INC. OR ITS CONTRIBUTORS BE LIABLE FOR ANY
// DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES
// (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
// LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON
// ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
// (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF THIS
// SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.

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

// MARK: - Constants & Fast String Helpers

private let maxShorthandLength = 18 // FIXME: Generate this from CSSProperties.json.

private enum ShorthandSeparator {
    case none
    case space
    case commaSpace
    case slash
    case doubleSlash
}

@inline(always)
private func appendASCIIByte(_ builder: inout WTF.StringBuilder, _ byte: UInt8) {
    var character = WTF.Latin1Character()
    character.value = byte
    builder.append(character)
}

@inline(always)
private func appendASCIIBytes(_ builder: inout WTF.StringBuilder, _ bytes: Span<UInt8>) {
    WebCore.cssomAppendLatin1(&builder, bytes)
}

@inline(always)
private func appendCommaSpace(_ builder: inout WTF.StringBuilder) {
    let bytes: InlineArray<2, UInt8> = [0x2C, 0x20]
    WebCore.cssomAppendLatin1(&builder, bytes.span)
}

@inline(always)
private func appendSlash(_ builder: inout WTF.StringBuilder) {
    let bytes: InlineArray<3, UInt8> = [0x20, 0x2F, 0x20]
    WebCore.cssomAppendLatin1(&builder, bytes.span)
}

@inline(always)
private func appendDoubleSlash(_ builder: inout WTF.StringBuilder) {
    let bytes: InlineArray<5, UInt8> = [0x20, 0x2F, 0x20, 0x2F, 0x20]
    WebCore.cssomAppendLatin1(&builder, bytes.span)
}

@inline(always)
private func appendSeparator(_ builder: inout WTF.StringBuilder, _ separator: ShorthandSeparator) {
    switch separator {
    case .none:
        return
    case .space:
        appendASCIIByte(&builder, 0x20)
    case .commaSpace:
        appendCommaSpace(&builder)
    case .slash:
        appendSlash(&builder)
    case .doubleSlash:
        appendDoubleSlash(&builder)
    }
}

@inline(always)
private func join2(_ a: borrowing WTF.String, _ b: borrowing WTF.String) -> WTF.String {
    WebCore.cssomJoin(a, b, WTF.String(), WTF.String(), false)
}

@inline(always)
private func join2Slash(_ a: borrowing WTF.String, _ b: borrowing WTF.String) -> WTF.String {
    WebCore.cssomJoin(a, b, WTF.String(), WTF.String(), true)
}

@inline(always)
private func join3(_ a: borrowing WTF.String, _ b: borrowing WTF.String, _ c: borrowing WTF.String) -> WTF.String {
    WebCore.cssomJoin(a, b, c, WTF.String(), false)
}

@inline(always)
private func join4(
    _ a: borrowing WTF.String,
    _ b: borrowing WTF.String,
    _ c: borrowing WTF.String,
    _ d: borrowing WTF.String
) -> WTF.String {
    WebCore.cssomJoin(a, b, c, d, false)
}

@inline(always)
private func keywordString(_ properties: WebCore.StyleProperties, _ id: WebCore.CSSValueID) -> WTF.String {
    WebCore.cssomName(properties, id.rawValue, 1)
}

@inline(always)
private func stringsEqual(_ lhs: borrowing WTF.String, _ rhs: borrowing WTF.String) -> Bool {
    lhs == rhs
}

@inline(always)
private func equalsASCIIBytes(_ string: borrowing WTF.String, _ expected: Span<UInt8>) -> Bool {
    guard Int(string.length()) == expected.count else {
        return false
    }
    if string.is8Bit() {
        let span: Span<WTF.Latin1Character> = string.span8()
        for index in expected.indices {
            if span[index].value != expected[index] {
                return false
            }
        }
        return true
    }
    let units: Span<UInt16> = string.checkedSpan16()
    for index in expected.indices {
        if units[index] != UInt16(expected[index]) {
            return false
        }
    }
    return true
}

@inline(always)
private func isCSSWideKeyword(_ valueID: WebCore.CSSValueID) -> Bool {
    switch valueID {
    case .Initial, .Inherit, .Unset, .Revert, .RevertLayer, .RevertRule:
        return true
    default:
        return false
    }
}

@inline(always)
private func isSystemFontShorthand(_ valueID: WebCore.CSSValueID) -> Bool {
    valueID.rawValue >= WebCore.CSSValueID.Caption.rawValue
        && valueID.rawValue <= WebCore.CSSValueID.StatusBar.rawValue
}

@inline(always)
private func cssValueListLengthOrNegativeOne(_ value: WebCore.CSSValue) -> Int32 {
    value.isValueList() ? WebCore.cssomCSSValueListCount(value) : -1
}

// MARK: - LayerValues

private struct LayerValues {
    var skipMask: UInt32 = 0
    let layerIndex: Int

    @inline(always)
    func isSkipped(_ index: Int) -> Bool {
        (skipMask & (UInt32(1) << UInt32(index))) != 0
    }

    @inline(always)
    mutating func setSkipped(_ index: Int, _ skipped: Bool) {
        let bit = UInt32(1) << UInt32(index)
        if skipped {
            skipMask |= bit
        } else {
            skipMask &= ~bit
        }
    }
}

// MARK: - ShorthandValueSource

@inline(never)
private func initialLonghandValue(_ properties: WebCore.StyleProperties, _ property: WebCore.CSSPropertyID) -> WebCore.CSSValue {
    WebCore.cssomInitialCSSValueForLonghand(properties, property).get()
}

private protocol ShorthandValueSource: ~Copyable, ~Escapable {
    func longhandValue(_ index: Int, property: WebCore.CSSPropertyID) -> WebCore.CSSValue
    func name(_ id: UInt16, isValueID: Bool) -> WTF.String
}

private struct StylePropertiesValueSource: ShorthandValueSource, ~Copyable, ~Escapable {
    let properties: WebCore.StyleProperties
    let propertyIndices: Span<Int32>

    @_lifetime(copy propertyIndices)
    init(properties: WebCore.StyleProperties, propertyIndices: Span<Int32>) {
        self.properties = properties
        self.propertyIndices = propertyIndices
    }

    @inline(always)
    func longhandValue(_ index: Int, property: WebCore.CSSPropertyID) -> WebCore.CSSValue {
        let propIndex = propertyIndices[index]
        if propIndex >= 0 {
            return WebCore.cssomStylePropertyValueAt(properties, UInt32(propIndex)).get()!
        }
        return initialLonghandValue(properties, property)
    }

    @inline(always)
    func name(_ id: UInt16, isValueID: Bool) -> WTF.String {
        WebCore.cssomName(properties, id, isValueID ? 1 : 0)
    }
}

private struct ExtractorValueSource: ShorthandValueSource, ~Copyable {
    let input: WebCore.CSSOMShorthandExtractorInput

    @inline(always)
    func longhandValue(_ index: Int, property: WebCore.CSSPropertyID) -> WebCore.CSSValue {
        input.valueAt(UInt32(index)).get()!
    }

    @inline(always)
    func name(_ id: UInt16, isValueID: Bool) -> WTF.String {
        input.name(id, isValueID)
    }
}

// MARK: - ShorthandSerializer

private struct ShorthandSerializer<Source: ShorthandValueSource & ~Copyable & ~Escapable>: ~Copyable, ~Escapable {
    let context: WebCore.CSS.SerializationContext
    let shorthandID: WebCore.CSSPropertyID
    let length: Int
    let longhandProperties: Span<WebCore.CSSPropertyID>
    let source: Source

    @_lifetime(copy longhandProperties, copy source)
    init(
        context: WebCore.CSS.SerializationContext,
        shorthandID: WebCore.CSSPropertyID,
        length: Int,
        longhandProperties: Span<WebCore.CSSPropertyID>,
        source: consuming Source
    ) {
        self.context = context
        self.shorthandID = shorthandID
        self.length = length
        self.longhandProperties = longhandProperties
        self.source = source
    }

    @inline(always)
    func keywordString(_ id: WebCore.CSSValueID) -> WTF.String {
        source.name(id.rawValue, isValueID: true)
    }

    @inline(always)
    func longhandProperty(_ index: Int) -> WebCore.CSSPropertyID {
        longhandProperties[index]
    }

    @inline(always)
    func longhandValue(_ index: Int) -> WebCore.CSSValue {
        source.longhandValue(index, property: longhandProperty(index))
    }

    @inline(always)
    func longhandIndex(_ index: Int, _ expected: WebCore.CSSPropertyID) -> Int {
        assert(longhandProperty(index) == expected)
        return index
    }

    @inline(always)
    func longhandValueID(_ index: Int) -> WebCore.CSSValueID {
        WebCore.longhandValueID(longhandProperty(index), longhandValue(index))
    }

    @inline(always)
    func isLonghandValueID(_ index: Int, _ valueID: WebCore.CSSValueID) -> Bool {
        longhandValueID(index) == valueID
    }

    @inline(always)
    func isLonghandValueNone(_ index: Int) -> Bool {
        isLonghandValueID(index, .None)
    }

    @inline(always)
    func isLonghandInitialValue(_ index: Int) -> Bool {
        WebCore.isInitialValueForLonghand(longhandProperty(index), longhandValue(index))
    }

    @inline(always)
    func serializeLonghandValue(
        _ index: Int,
        context: WebCore.CSS.SerializationContext
    ) -> WTF.String {
        WebCore.serializeLonghandValue(context, longhandProperty(index), longhandValue(index))
    }

    func subsequentLonghandsHaveInitialValues(from startIndex: Int) -> Bool {
        for index in startIndex..<length {
            if !isLonghandInitialValue(index) {
                return false
            }
        }
        return true
    }

    // MARK: - Dispatch

    func serialize(context: WebCore.CSS.SerializationContext) -> WTF.String {
        switch shorthandID {
        case .All:
            return WTF.String()
        case .Animation, .Background, .BackgroundPosition, .Mask, .MaskPosition, .Transition,
            .WebkitMask, .WebkitMaskPosition:
            return serializeLayered(context: context)
        case .Border:
            return serializeBorder(sectionLength: 4, context: context)
        case .BorderBlock, .BorderInline:
            return serializeBorder(sectionLength: 2, context: context)
        case .BorderBlockColor, .BorderBlockStyle, .BorderBlockWidth,
            .BorderInlineColor, .BorderInlineStyle, .BorderInlineWidth,
            .BorderSpacing, .ContainIntrinsicSize,
            .CornerBlockEndShape, .CornerBlockStartShape, .CornerBottomShape,
            .CornerInlineEndShape, .CornerInlineStartShape, .CornerLeftShape,
            .CornerRightShape, .CornerTopShape,
            .Gap, .InsetBlock, .InsetInline, .MarginBlock, .MarginInline,
            .MaxSize, .MinSize, .Overflow, .OverscrollBehavior,
            .PaddingBlock, .PaddingInline, .PlaceContent, .PlaceItems, .PlaceSelf,
            .ScrollMarginBlock, .ScrollMarginInline, .ScrollPaddingBlock, .ScrollPaddingInline,
            .Size:
            return serializePair(context: context)
        case .CornerTopLeft, .CornerTopRight, .CornerBottomLeft, .CornerBottomRight,
            .CornerStartStart, .CornerStartEnd, .CornerEndStart, .CornerEndEnd,
            .CornerTop, .CornerRight, .CornerBottom, .CornerLeft,
            .CornerBlockStart, .CornerBlockEnd, .CornerInlineStart, .CornerInlineEnd,
            .Corner:
            return serializeCorner(context: context)
        case .BlockStep, .BorderBlockEnd, .BorderBlockStart, .BorderBottom,
            .BorderInlineEnd, .BorderInlineStart, .BorderLeft, .BorderRight, .BorderTop,
            .ColumnRule, .Columns, .FlexFlow, .ListStyle, .Outline, .TextEmphasis,
            .TextDecoration:
            return serializeLonghandsOmittingInitialValues(context: context)
        case .WebkitTextStroke:
            return serializeLonghands(context: context)
        case .BorderColor, .BorderStyle, .BorderWidth, .CornerShape, .Inset,
            .Margin, .Padding, .ScrollMargin, .ScrollPadding:
            return serializeQuad(context: context)
        case .BorderImage, .WebkitBorderImage:
            return serializeBorderImage(context: context)
        case .WebkitMaskBoxImage, .MaskBorder:
            return serializeMaskBorder(context: context)
        case .BorderRadius, .WebkitBorderRadius:
            return serializeBorderRadius(context: context)
        case .BorderBlockEndRadius, .BorderBlockStartRadius, .BorderBottomRadius,
            .BorderInlineEndRadius, .BorderInlineStartRadius, .BorderLeftRadius,
            .BorderRightRadius, .BorderTopRadius:
            return serializeBorderRadiusSide(context: context)
        case .Container:
            return serializeLonghandsOmittingTrailingInitialValue(separator: .slash, context: context)
        case .Flex, .PerspectiveOrigin:
            return serializeLonghands(context: context)
        case .Font:
            return serializeFont(context: context)
        case .FontVariant:
            return serializeFontVariant(context: context)
        case .FontSynthesis:
            return serializeFontSynthesis()
        case .Grid:
            return serializeGrid(context: context)
        case .GridArea:
            return serializeGridArea(context: context)
        case .GridColumn, .GridRow:
            return serializeGridRowColumn(context: context)
        case .GridTemplate:
            return serializeGridTemplate(context: context)
        case .HyphenateLimitChars:
            return serializeHyphenateLimitChars(context: context)
        case .LineClamp:
            return serializeLineClamp(context: context)
        case .WebkitLineClamp:
            return serializeLegacyLineClamp(context: context)
        case .Marker:
            return serializeCommonValue(startIndex: 0, count: length, context: context)
        case .Offset:
            return serializeOffset(context: context)
        case .PageBreakAfter, .PageBreakBefore:
            return serializePageBreak()
        case .PageBreakInside, .WebkitColumnBreakInside:
            return serializeBreakInside()
        case .PositionTry:
            return serializePositionTry(context: context)
        case .TextDecorationSkip, .WebkitBackgroundSize, .WebkitPerspective, .WebkitTextOrientation:
            return serializeLonghandValue(0, context: context)
        case .TransformOrigin:
            return serializeLonghandsOmittingTrailingInitialValue(separator: .space, context: context)
        case .TextWrap:
            return serializeTextWrap()
        case .TextBox:
            return serializeTextBox(context: context)
        case .WebkitColumnBreakAfter, .WebkitColumnBreakBefore:
            return serializeColumnBreak()
        case .WhiteSpace:
            return serializeWhiteSpace(context: context)
        case .ScrollTimeline, .ViewTimeline:
            return serializeCoordinatingListPropertyGroup(context: context)
        case .AnimationRange, .TimelineTriggerActivationRange, .TimelineTriggerActiveRange:
            return serializeAnimationRange(context: context)
        default:
            assertionFailure("Unhandled shorthand property")
            return WTF.String()
        }
    }

    // MARK: - Generic Longhand Serializers

    func serializeLonghands(context: WebCore.CSS.SerializationContext) -> WTF.String {
        serializeLonghands(lengthLimit: length, separator: .space, context: context)
    }

    func serializeLonghands(
        lengthLimit: Int,
        separator: ShorthandSeparator = .space,
        context: WebCore.CSS.SerializationContext
    ) -> WTF.String {
        assert(lengthLimit <= length)
        if lengthLimit == 1 {
            return serializeLonghandValue(0, context: context)
        }
        if lengthLimit == 2 {
            let a = serializeLonghandValue(0, context: context)
            let b = serializeLonghandValue(1, context: context)
            return separator == .slash ? join2Slash(a, b) : join2(a, b)
        }
        var builder = WTF.StringBuilder()
        builder.reserveCapacity(UInt32(lengthLimit * 8))
        for index in 0..<lengthLimit {
            if index > 0 {
                appendSeparator(&builder, separator)
            }
            builder.append(serializeLonghandValue(index, context: context))
        }
        return WebCore.cssomStringOf(&builder)
    }

    func serializeLonghandsOmittingInitialValues(
        context: WebCore.CSS.SerializationContext
    ) -> WTF.String {
        var builder = WTF.StringBuilder()
        var wroteAny = false
        for index in 0..<length {
            if !isLonghandInitialValue(index) {
                if wroteAny {
                    appendASCIIByte(&builder, 0x20)
                }
                builder.append(serializeLonghandValue(index, context: context))
                wroteAny = true
            }
        }
        return wroteAny ? WebCore.cssomStringOf(&builder) : serializeLonghandValue(0, context: context)
    }

    func serializeLonghandsOmittingTrailingInitialValue(
        separator: ShorthandSeparator = .space,
        context: WebCore.CSS.SerializationContext
    ) -> WTF.String {
        assert(length >= 2)
        let omitLast = isLonghandInitialValue(length - 1) ? 1 : 0
        return serializeLonghands(lengthLimit: length - omitLast, separator: separator, context: context)
    }

    func serializeCommonValue(
        startIndex: Int,
        count: Int,
        context: WebCore.CSS.SerializationContext
    ) -> WTF.String {
        var result = WTF.String()
        for offset in 0..<count {
            let text = serializeLonghandValue(startIndex + offset, context: context)
            if result.isNull() {
                result = text
            } else if !stringsEqual(result, text) {
                return WTF.String()
            }
        }
        return result
    }

    func serializePair(context: WebCore.CSS.SerializationContext) -> WTF.String {
        assert(length == 2)
        let first = serializeLonghandValue(0, context: context)
        let second = serializeLonghandValue(1, context: context)
        if !stringsEqual(first, second) {
            return join2(first, second)
        }
        return first
    }

    func serializeQuad(context: WebCore.CSS.SerializationContext) -> WTF.String {
        assert(length == 4)
        let top = serializeLonghandValue(0, context: context)
        let right = serializeLonghandValue(1, context: context)
        let bottom = serializeLonghandValue(2, context: context)
        let left = serializeLonghandValue(3, context: context)

        if !stringsEqual(left, right) {
            return join4(top, right, bottom, left)
        }
        if !stringsEqual(bottom, top) {
            return join3(top, right, bottom)
        }
        if !stringsEqual(right, top) {
            return join2(top, right)
        }
        return top
    }

    // MARK: - Corners

    // The corner shorthands serialize as `<radius> || <shape>`, omitting a
    // component that is at its initial value. A zero percentage radius is not the
    // initial value and is therefore kept.
    // https://drafts.csswg.org/css-borders-4/#corner-shorthands

    func serializeCornerRadii(
        count: Int,
        context: WebCore.CSS.SerializationContext
    ) -> WTF.String {
        var horizontal = [4 of WebCore.CSSValue?](repeating: nil)
        var vertical = [4 of WebCore.CSSValue?](repeating: nil)
        for index in 0..<count {
            let value = longhandValue(index)
            horizontal[index] = value.first()
            vertical[index] = value.second()
        }

        var serializeVertical = false
        for index in 0..<count {
            if !horizontal[index]!.equals(vertical[index]!) {
                serializeVertical = true
                break
            }
        }

        // A single corner is written as `<horizontal> <vertical>` rather than with a slash.
        if count == 1 {
            let h0 = horizontal[0]!.cssText(context)
            if !serializeVertical {
                return h0
            }
            return join2(h0, vertical[0]!.cssText(context))
        }

        func appendAxis(
            _ builder: inout WTF.StringBuilder,
            _ radii: borrowing [4 of WebCore.CSSValue?],
            context: WebCore.CSS.SerializationContext
        ) {
            var lastIndex = count - 1
            while lastIndex > 0 && radii[lastIndex]!.equals(radii[lastIndex == 3 ? 1 : 0]!) {
                lastIndex -= 1
            }
            for index in 0...lastIndex {
                if index > 0 {
                    appendASCIIByte(&builder, 0x20)
                }
                builder.append(radii[index]!.cssText(context))
            }
        }

        var builder = WTF.StringBuilder()
        appendAxis(&builder, horizontal, context: context)
        if serializeVertical {
            appendSlash(&builder)
            appendAxis(&builder, vertical, context: context)
        }
        return WebCore.cssomStringOf(&builder)
    }

    func serializeCornerShapes(
        count: Int,
        context: WebCore.CSS.SerializationContext
    ) -> WTF.String {
        var shapes = [4 of WTF.String](repeating: WTF.String())
        for index in 0..<count {
            shapes[index] = serializeLonghandValue(count + index, context: context)
        }

        var lastIndex = count - 1
        while lastIndex > 0 && stringsEqual(shapes[lastIndex], shapes[lastIndex == 3 ? 1 : 0]) {
            lastIndex -= 1
        }

        var builder = WTF.StringBuilder()
        for index in 0...lastIndex {
            if index > 0 {
                appendASCIIByte(&builder, 0x20)
            }
            builder.append(shapes[index])
        }
        return WebCore.cssomStringOf(&builder)
    }

    func serializeCorner(context: WebCore.CSS.SerializationContext) -> WTF.String {
        assert(length % 2 == 0)
        let count = length / 2

        let shapes = serializeCornerShapes(count: count, context: context)
        let radii = serializeCornerRadii(count: count, context: context)

        let roundBytes: InlineArray<5, UInt8> = [0x72, 0x6F, 0x75, 0x6E, 0x64] // "round"
        if equalsASCIIBytes(shapes, roundBytes.span) {
            return radii
        }
        let zeroPxBytes: InlineArray<3, UInt8> = [0x30, 0x70, 0x78] // "0px"
        if equalsASCIIBytes(radii, zeroPxBytes.span) {
            return shapes
        }
        return join2(shapes, radii)
    }

    // MARK: - Layered & Coordinating List Shorthands

    @inline(always)
    private func layerValue(
        at index: Int,
        layerIndex: Int,
        listLengths: borrowing [18 of Int32]
    ) -> WebCore.CSSValue? {
        let listLen = listLengths.span[index]
        let value = longhandValue(index)
        if listLen >= 0 {
            return layerIndex < Int(listLen)
                ? WebCore.cssomCSSValueListItemAt(value, UInt32(layerIndex)).get()
                : nil
        }
        return value
    }

    @inline(always)
    private func layerValueIDIncludingCustomIdent(
        at index: Int,
        property: WebCore.CSSPropertyID,
        layerIndex: Int,
        listLengths: borrowing [18 of Int32]
    ) -> WebCore.CSSValueID {
        guard let value = layerValue(at: index, layerIndex: layerIndex, listLengths: listLengths) else {
            return .Invalid
        }
        if value.isCustomIdentValue() {
            let customIdentID = WebCore.cssomCustomIdentValueKeywordID(value)
            if customIdentID != .Invalid {
                return customIdentID
            }
        }
        return WebCore.longhandValueID(property, value)
    }

    private func serializeLayer(
        _ layer: LayerValues,
        listLengths: borrowing [18 of Int32],
        into builder: inout WTF.StringBuilder,
        context: WebCore.CSS.SerializationContext
    ) {
        // If all are skipped, then serialize the first.
        let allMask = (UInt32(1) << UInt32(length)) - UInt32(1)
        let allSkipped = (layer.skipMask & allMask) == allMask

        var separator: ShorthandSeparator = builder.isEmpty() ? .none : .commaSpace
        for index in 0..<length {
            if allSkipped ? (index != 0) : layer.isSkipped(index) {
                continue
            }
            let longhand = longhandProperty(index)
            if longhand == .BackgroundSize || longhand == .MaskSize {
                separator = .slash
            }
            appendSeparator(&builder, separator)
            if let value = layerValue(at: index, layerIndex: layer.layerIndex, listLengths: listLengths) {
                builder.append(WebCore.serializeLonghandValue(context, longhand, value))
            } else {
                builder.append(source.name(longhand.rawValue, isValueID: false))
            }
            separator = .space
        }
    }

    func serializeCoordinatingListPropertyGroup(
        context: WebCore.CSS.SerializationContext
    ) -> WTF.String {
        assert(length > 1)

        // https://drafts.csswg.org/css-values-4/#linked-properties

        // First, figure out the number of items in the coordinating list base property,
        // which we'll need to match for all coordinated longhands.
        var listLengths = [18 of Int32](repeating: -1)
        var itemCount = 1
        let baseLength = cssValueListLengthOrNegativeOne(longhandValue(0))
        listLengths[0] = baseLength
        if baseLength >= 0 {
            itemCount = max(Int(baseLength), itemCount)
        }

        // If any longhand has a different number of items than the coordinating list base
        // property, there is no serialization that will round-trip, so the serialization fails.
        for index in 1..<length {
            let listLength = cssValueListLengthOrNegativeOne(longhandValue(index))
            listLengths[index] = listLength
            if listLength >= 0 && Int(listLength) != itemCount {
                return WTF.String()
            }
        }

        var builder = WTF.StringBuilder()
        builder.reserveCapacity(UInt32(itemCount * 16))
        for listItemIndex in 0..<itemCount {
            var layer = LayerValues(layerIndex: listItemIndex)
            for index in 0..<length {
                let prop = longhandProperty(index)
                if let item = layerValue(at: index, layerIndex: listItemIndex, listLengths: listLengths) {
                    if WebCore.isInitialValueForLonghand(prop, item) {
                        layer.setSkipped(index, true)
                    }
                } else {
                    layer.setSkipped(index, true)
                }
            }
            // The coordinating list base property must never be skipped.
            layer.setSkipped(0, false)
            serializeLayer(layer, listLengths: listLengths, into: &builder, context: context)
        }
        return WebCore.cssomStringOf(&builder)
    }

    func serializeLayered(context: WebCore.CSS.SerializationContext) -> WTF.String {
        let allMask = (UInt32(1) << UInt32(length)) - UInt32(1)
        var listLengths: [18 of Int32] = [-1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1]
        var skipMasks: [16 of UInt32] = [
            allMask, allMask, allMask, allMask, allMask, allMask, allMask, allMask,
            allMask, allMask, allMask, allMask, allMask, allMask, allMask, allMask,
        ]
        var numLayers = 1
        var backgroundColorUnskippedIndex = -1

        for index in 0..<length {
            let prop = longhandProperty(index)
            let value = longhandValue(index)
            let listLength = cssValueListLengthOrNegativeOne(value)
            listLengths[index] = listLength
            let bit = UInt32(1) << UInt32(index)
            if listLength >= 0 {
                let count = Int(listLength)
                if count > numLayers {
                    numLayers = count
                }
                let limit = count < 16 ? count : 16
                for layerIndex in 0..<limit {
                    let item = WebCore.cssomCSSValueListItemAt(value, UInt32(layerIndex)).get()
                    if !WebCore.isInitialValueForLonghand(prop, item) {
                        skipMasks[layerIndex] &= ~bit
                    }
                }
            } else {
                // Color is only in the last layer. Other singletons are only in the first.
                if !WebCore.isInitialValueForLonghand(prop, value) {
                    if prop == .BackgroundColor {
                        backgroundColorUnskippedIndex = index
                    } else {
                        skipMasks[0] &= ~bit
                    }
                }
            }
        }

        if backgroundColorUnskippedIndex >= 0 && numLayers - 1 < 16 {
            skipMasks[numLayers - 1] &= ~(UInt32(1) << UInt32(backgroundColorUnskippedIndex))
        }

        var builder = WTF.StringBuilder()
        builder.reserveCapacity(UInt32(numLayers * 24))
        for layerIndex in 0..<numLayers {
            var layer = LayerValues(layerIndex: layerIndex)
            if layerIndex < 16 {
                layer.skipMask = skipMasks[layerIndex]
            } else {
                for index in 0..<length {
                    let prop = longhandProperty(index)
                    let listLen = listLengths.span[index]
                    if listLen >= 0 {
                        if layerIndex < Int(listLen) {
                            let item = WebCore.cssomCSSValueListItemAt(longhandValue(index), UInt32(layerIndex)).get()
                            if WebCore.isInitialValueForLonghand(prop, item) {
                                layer.setSkipped(index, true)
                            }
                        } else {
                            layer.setSkipped(index, true)
                        }
                    } else {
                        let singletonLayer = prop == .BackgroundColor ? (numLayers - 1) : 0
                        if layerIndex != singletonLayer || WebCore.isInitialValueForLonghand(prop, longhandValue(index)) {
                            layer.setSkipped(index, true)
                        }
                    }
                }
            }

            var hasUnskippedValue = false
            for index in 0..<length {
                let longhand = longhandProperty(index)

                // A single box value sets both background-origin and background-clip.
                // A single geometry-box value sets both mask-origin and mask-clip.
                // A single geometry-box value sets both mask-origin and -webkit-mask-clip.
                if longhand == .BackgroundClip || longhand == .MaskClip || longhand == .WebkitMaskClip {
                    // The previous property is origin.
                    assert(index >= 1)
                    let prevProp = longhandProperty(index - 1)
                    assert(prevProp == .BackgroundOrigin || prevProp == .MaskOrigin)
                    if !layer.isSkipped(index - 1) || !layer.isSkipped(index) {
                        let originVal = layerValue(at: index - 1, layerIndex: layerIndex, listLengths: listLengths)
                        let clipVal = layerValue(at: index, layerIndex: layerIndex, listLengths: listLengths)
                        let originID = originVal.map { WebCore.longhandValueID(prevProp, $0) }
                        let clipID = clipVal.map { WebCore.longhandValueID(longhand, $0) }
                        if let originID, let clipID, originID == clipID {
                            // If the two are the same, one value sets both.
                            if !layer.isSkipped(index - 1) && !layer.isSkipped(index) {
                                layer.setSkipped(index, true)
                            }
                        } else {
                            // If the two are different, both need to be serialized, unless clip is invalid as origin.
                            if clipID == .NoClip {
                                continue
                            }
                            if clipID == .BorderArea || (clipVal?.isPair() ?? false) {
                                layer.setSkipped(index - 1, originID == .BorderBox)
                                continue
                            }
                            layer.setSkipped(index - 1, false)
                            layer.setSkipped(index, false)
                        }
                    }
                }

                // A single background-position value (identifier or numeric) sets the other value to center.
                // A single mask-position value (identifier or numeric) sets the other value to center.
                // Order matters when one is numeric, but not when both are identifiers.
                if longhand == .BackgroundPositionY || longhand == .WebkitMaskPositionY {
                    // The previous property is X.
                    assert(index >= 1)
                    assert(longhandProperty(index - 1) == .BackgroundPositionX || longhandProperty(index - 1) == .WebkitMaskPositionX)
                    if length == 2 {
                        assert(index == 1)
                        layer.setSkipped(0, false)
                        layer.setSkipped(1, false)
                    } else {
                        // Always serialize positions to at least 2 values.
                        // https://drafts.csswg.org/css-values-4/#position-serialization
                        if !layer.isSkipped(index - 1) {
                            layer.setSkipped(index, false)
                        }
                    }
                }

                // If we get to "animation-timeline" and yet haven't encountered an unskipped value,
                // this means that this "animation" shorthand only has initial values for the non
                // reset-only longhands and so we cannot serialize it. We only do this when we deal
                // with multiple layers since the single "none" case would be caught otherwise.
                if numLayers > 1 && longhand == .AnimationTimeline && !hasUnskippedValue {
                    return WTF.String()
                }

                if layer.isSkipped(index) {
                    continue
                }

                hasUnskippedValue = true

                // If we encounter one of the reset-only "animation" longhands and the value was not skipped,
                // then it was set to a non-initial value and we cannot serialize it.
                if longhand == .AnimationTimeline || longhand == .AnimationRangeStart || longhand == .AnimationRangeEnd {
                    return WTF.String()
                }

                // The syntax for background-size means that if it is present, background-position must be too.
                // The syntax for mask-size means that if it is present, mask-position must be too.
                if longhand == .BackgroundSize || longhand == .MaskSize {
                    // The previous properties are X and Y.
                    assert(index >= 2)
                    assert(longhandProperty(index - 2) == .BackgroundPositionX || longhandProperty(index - 2) == .WebkitMaskPositionX)
                    assert(longhandProperty(index - 1) == .BackgroundPositionY || longhandProperty(index - 1) == .WebkitMaskPositionY)
                    layer.setSkipped(index - 2, false)
                    layer.setSkipped(index - 1, false)
                }

                // The first value in each animation shorthand that can be parsed as a time is assigned to
                // animation-duration, and the second is assigned to animation-delay, so we must serialize
                // both if we are serializing animation-delay.
                if longhand == .AnimationDelay {
                    layer.setSkipped(longhandIndex(0, .AnimationDuration), false)
                }
            }

            // In the animation shorthand, if the value of animation-name could be parsed as one of
            // the other longhands that longhand must be serialized to avoid ambiguity.
            if shorthandID == .Animation {
                let animationTimingFunctionIndex = longhandIndex(1, .AnimationTimingFunction)
                let animationIterationCountIndex = longhandIndex(3, .AnimationIterationCount)
                let animationDirectionIndex = longhandIndex(4, .AnimationDirection)
                let animationFillModeIndex = longhandIndex(5, .AnimationFillMode)
                let animationPlayStateIndex = longhandIndex(6, .AnimationPlayState)
                let animationNameIndex = longhandIndex(7, .AnimationName)
                if !layer.isSkipped(animationNameIndex) {
                    switch layerValueIDIncludingCustomIdent(at: animationNameIndex, property: .AnimationName, layerIndex: layerIndex, listLengths: listLengths) {
                    case .Alternate, .AlternateReverse, .Normal, .Reverse:
                        layer.setSkipped(animationDirectionIndex, false)
                    case .Backwards, .Both, .Forwards:
                        layer.setSkipped(animationFillModeIndex, false)
                    case .Ease, .EaseIn, .EaseInOut, .EaseOut, .Linear, .StepEnd, .StepStart:
                        layer.setSkipped(animationTimingFunctionIndex, false)
                    case .Infinite:
                        layer.setSkipped(animationIterationCountIndex, false)
                    case .Paused, .Running:
                        layer.setSkipped(animationPlayStateIndex, false)
                    default:
                        break
                    }
                }
            }

            serializeLayer(layer, listLengths: listLengths, into: &builder, context: context)
        }

        return WebCore.cssomStringOf(&builder)
    }

    // MARK: - Border & Mask Border

    func serializeBorder(
        sectionLength: Int,
        context: WebCore.CSS.SerializationContext
    ) -> WTF.String {
        assert(3 * sectionLength <= length)

        var mustSerializeAsEmptyString = false

        func serializeSection(
            _ index: Int,
            defaultBytes: Span<UInt8>,
            context: WebCore.CSS.SerializationContext
        ) -> WTF.String {
            let value = serializeCommonValue(startIndex: index * sectionLength, count: sectionLength, context: context)
            if value.isNull() {
                mustSerializeAsEmptyString = true
                return value
            }
            if equalsASCIIBytes(value, defaultBytes) {
                return WTF.String()
            }
            return value
        }

        let mediumBytes: InlineArray<6, UInt8> = [0x6D, 0x65, 0x64, 0x69, 0x75, 0x6D] // "medium"
        let noneBytes: InlineArray<4, UInt8> = [0x6E, 0x6F, 0x6E, 0x65] // "none"
        let currentColorBytes: InlineArray<12, UInt8> = [0x63, 0x75, 0x72, 0x72, 0x65, 0x6E, 0x74, 0x63, 0x6F, 0x6C, 0x6F, 0x72] // "currentcolor"

        let width = serializeSection(0, defaultBytes: mediumBytes.span, context: context)
        if mustSerializeAsEmptyString {
            return WTF.String()
        }
        let style = serializeSection(1, defaultBytes: noneBytes.span, context: context)
        if mustSerializeAsEmptyString {
            return WTF.String()
        }
        let color = serializeSection(2, defaultBytes: currentColorBytes.span, context: context)
        if mustSerializeAsEmptyString || !subsequentLonghandsHaveInitialValues(from: 3 * sectionLength) {
            return WTF.String()
        }

        let bits = (!width.isNull() ? 4 : 0) | (!style.isNull() ? 2 : 0) | (!color.isNull() ? 1 : 0)
        switch bits {
        case 0b000:
            return keywordString(.Medium)
        case 0b001:
            return color
        case 0b010:
            return style
        case 0b011:
            return join2(style, color)
        case 0b100:
            return width
        case 0b101:
            return join2(width, color)
        case 0b110:
            return join2(width, style)
        case 0b111:
            return join3(width, style, color)
        default:
            assertionFailure()
            return WTF.String()
        }
    }

    func serializeBorderImage(context: WebCore.CSS.SerializationContext) -> WTF.String {
        assert(length == 5)
        var builder = WTF.StringBuilder()
        var omittedSlice = false
        var omittedWidth = false
        var separator = ShorthandSeparator.none

        for index in 0..<length {
            let property = longhandProperty(index)
            if isLonghandInitialValue(index) {
                if property == .BorderImageSlice {
                    omittedSlice = true
                } else if property == .BorderImageWidth {
                    omittedWidth = true
                }
                continue
            }
            if omittedSlice && (property == .BorderImageWidth || property == .BorderImageOutset) {
                return WTF.String()
            }

            let value = longhandValue(index)
            let valueText: WTF.String
            // -webkit-border-image has a legacy behavior that makes fixed border slices also set the border widths.
            if value.isBorderImageWidthValue() {
                valueText = WebCore.cssomSerializeBorderImageWidthForShorthand(context, value, shorthandID == .WebkitBorderImage)
                if valueText.isNull() {
                    return WTF.String()
                }
            } else {
                valueText = WebCore.serializeLonghandValue(context, property, value)
            }

            if property == .BorderImageWidth {
                separator = .slash
            } else if property == .BorderImageOutset {
                separator = omittedWidth ? .doubleSlash : .slash
            }
            appendSeparator(&builder, separator)
            builder.append(valueText)
            separator = .space
        }

        if builder.isEmpty() {
            return keywordString(.None)
        }
        return WebCore.cssomStringOf(&builder)
    }

    func serializeMaskBorder(context: WebCore.CSS.SerializationContext) -> WTF.String {
        assert(length == 5)
        var builder = WTF.StringBuilder()
        var omittedSlice = false
        var omittedWidth = false
        var separator = ShorthandSeparator.none

        for index in 0..<length {
            let property = longhandProperty(index)
            if isLonghandInitialValue(index) {
                if property == .MaskBorderSlice {
                    omittedSlice = true
                } else if property == .MaskBorderWidth {
                    omittedWidth = true
                }
                continue
            }
            if omittedSlice && (property == .MaskBorderWidth || property == .MaskBorderOutset) {
                return WTF.String()
            }

            let valueText = serializeLonghandValue(index, context: context)

            if property == .MaskBorderWidth {
                separator = .slash
            } else if property == .MaskBorderOutset {
                separator = omittedWidth ? .doubleSlash : .slash
            }
            appendSeparator(&builder, separator)
            builder.append(valueText)
            separator = .space
        }

        if builder.isEmpty() {
            return keywordString(.None)
        }
        return WebCore.cssomStringOf(&builder)
    }

    func serializeBorderRadius(context: WebCore.CSS.SerializationContext) -> WTF.String {
        assert(length == 4)
        var horizontalRadii = [4 of WebCore.CSSValue?](repeating: nil)
        var verticalRadii = [4 of WebCore.CSSValue?](repeating: nil)
        for index in 0..<4 {
            let value = longhandValue(index)
            horizontalRadii[index] = value.first()
            verticalRadii[index] = value.second()
        }

        var serializeBoth = false
        for index in 0..<4 {
            if !horizontalRadii[index]!.equals(verticalRadii[index]!) {
                serializeBoth = true
                break
            }
        }

        var builder = WTF.StringBuilder()

        func appendRadii(
            _ builder: inout WTF.StringBuilder,
            _ r: borrowing [4 of WebCore.CSSValue?],
            context: WebCore.CSS.SerializationContext
        ) {
            let r0 = r[0]!
            let r1 = r[1]!
            let r2 = r[2]!
            let r3 = r[3]!
            if !r3.equals(r1) {
                builder.append(r0.cssText(context))
                appendASCIIByte(&builder, 0x20)
                builder.append(r1.cssText(context))
                appendASCIIByte(&builder, 0x20)
                builder.append(r2.cssText(context))
                appendASCIIByte(&builder, 0x20)
                builder.append(r3.cssText(context))
            } else if !r2.equals(r0) || (shorthandID == .WebkitBorderRadius && !serializeBoth && !r1.equals(r0)) {
                builder.append(r0.cssText(context))
                appendASCIIByte(&builder, 0x20)
                builder.append(r1.cssText(context))
                appendASCIIByte(&builder, 0x20)
                builder.append(r2.cssText(context))
            } else if !r1.equals(r0) {
                builder.append(r0.cssText(context))
                appendASCIIByte(&builder, 0x20)
                builder.append(r1.cssText(context))
            } else {
                builder.append(r0.cssText(context))
            }
        }

        appendRadii(&builder, horizontalRadii, context: context)
        if serializeBoth {
            appendSlash(&builder)
            appendRadii(&builder, verticalRadii, context: context)
        }
        return WebCore.cssomStringOf(&builder)
    }

    func serializeBorderRadiusSide(context: WebCore.CSS.SerializationContext) -> WTF.String {
        assert(length == 2)
        var horizontalRadii = [2 of WebCore.CSSValue?](repeating: nil)
        var verticalRadii = [2 of WebCore.CSSValue?](repeating: nil)
        for index in 0..<2 {
            let value = longhandValue(index)
            horizontalRadii[index] = value.first()
            verticalRadii[index] = value.second()
        }

        var serializeBoth = false
        for index in 0..<2 {
            if !horizontalRadii[index]!.equals(verticalRadii[index]!) {
                serializeBoth = true
                break
            }
        }

        var builder = WTF.StringBuilder()

        func appendRadii(
            _ builder: inout WTF.StringBuilder,
            _ r: borrowing [2 of WebCore.CSSValue?],
            context: WebCore.CSS.SerializationContext
        ) {
            let r0 = r[0]!
            let r1 = r[1]!
            builder.append(r0.cssText(context))
            if !r1.equals(r0) {
                appendASCIIByte(&builder, 0x20)
                builder.append(r1.cssText(context))
            }
        }

        appendRadii(&builder, horizontalRadii, context: context)
        if serializeBoth {
            appendSlash(&builder)
            appendRadii(&builder, verticalRadii, context: context)
        }
        return WebCore.cssomStringOf(&builder)
    }

    // MARK: - Break Shorthands

    func serializeBreakInside() -> WTF.String {
        let keyword = longhandValueID(0)
        switch keyword {
        case .Auto, .Avoid:
            return keywordString(keyword)
        default:
            return WTF.String()
        }
    }

    func serializeColumnBreak() -> WTF.String {
        switch longhandValueID(0) {
        case .Column:
            return keywordString(.Always)
        case .AvoidColumn:
            return keywordString(.Avoid)
        case .Auto:
            return keywordString(.Auto)
        default:
            return WTF.String()
        }
    }

    func serializePageBreak() -> WTF.String {
        let keyword = longhandValueID(0)
        switch keyword {
        case .Page:
            return keywordString(.Always)
        case .Auto, .Avoid, .Left, .Right:
            return keywordString(keyword)
        default:
            return WTF.String()
        }
    }

    // MARK: - Font Shorthands

    func serializeFont(context: WebCore.CSS.SerializationContext) -> WTF.String {
        let styleIndex = longhandIndex(0, .FontStyle)
        let capsIndex = longhandIndex(1, .FontVariantCaps)
        let weightIndex = longhandIndex(2, .FontWeight)
        let widthIndex = longhandIndex(3, .FontWidth)
        let sizeIndex = longhandIndex(4, .FontSize)
        let lineHeightIndex = longhandIndex(5, .LineHeight)
        let familyIndex = longhandIndex(6, .FontFamily)

        let styleVal = longhandValue(styleIndex)
        let capsVal = longhandValue(capsIndex)
        let weightVal = longhandValue(weightIndex)
        let widthVal = longhandValue(widthIndex)
        let sizeVal = longhandValue(sizeIndex)
        let lineHeightVal = longhandValue(lineHeightIndex)
        let familyVal = longhandValue(familyIndex)

        // If all properties are set to the same system font shorthand, serialize as that.
        // If some but not all properties are, the font shorthand can't represent that, serialize as empty string.
        // Properties after font-family are reset but not represented by the shorthand.
        var specialKeyword: WebCore.CSSValueID? = nil
        var allSpecialKeywords = true
        var subsequentAllInitial = true

        @inline(always)
        func checkSystemFont(_ value: WebCore.CSSValue) -> Bool {
            let keyword = WebCore.valueID(value)
            if !isSystemFontShorthand(keyword) {
                allSpecialKeywords = false
            } else {
                if let existing = specialKeyword, existing != keyword {
                    return false
                }
                specialKeyword = keyword
            }
            return true
        }

        if !checkSystemFont(styleVal) || !checkSystemFont(capsVal) || !checkSystemFont(weightVal)
            || !checkSystemFont(widthVal) || !checkSystemFont(sizeVal)
            || !checkSystemFont(lineHeightVal) || !checkSystemFont(familyVal) {
            return WTF.String()
        }

        for index in (familyIndex + 1)..<length {
            let prop = longhandProperty(index)
            let val = longhandValue(index)
            if !checkSystemFont(val) {
                return WTF.String()
            }
            if subsequentAllInitial && !WebCore.isInitialValueForLonghand(prop, val) {
                subsequentAllInitial = false
            }
        }

        if let specialKeyword {
            return allSpecialKeywords ? keywordString(specialKeyword) : WTF.String()
        }
        if !subsequentAllInitial {
            return WTF.String()
        }

        // Only two values of variant-caps can be serialized in the font shorthand.
        // If the value is anything else, serialize as empty string.
        let capsKeyword = WebCore.longhandValueID(.FontVariantCaps, capsVal)
        if capsKeyword != .Normal && capsKeyword != .SmallCaps {
            return WTF.String()
        }

        // Font width values can only be serialized in the font shorthand as keywords, since percentages are also valid font sizes.
        // If a font width percentage can be expressed as a keyword, then do that.
        var widthKeyword = WebCore.longhandValueID(.FontWidth, widthVal)
        if widthKeyword == .Invalid {
            widthKeyword = WebCore.cssomFontWidthKeywordForPrimitiveValue(widthVal)
            if widthKeyword == .Invalid {
                return WTF.String()
            }
        }

        let includeStyle = !WebCore.isInitialValueForLonghand(.FontStyle, styleVal)
        let includeCaps = capsKeyword != .Normal
        let includeWeight = !WebCore.isInitialValueForLonghand(.FontWeight, weightVal)
        let includeWidth = widthKeyword != .Normal
        let includeLineHeight = !WebCore.isInitialValueForLonghand(.LineHeight, lineHeightVal)

        var builder = WTF.StringBuilder()
        builder.reserveCapacity(32)
        if includeStyle {
            builder.append(WebCore.serializeLonghandValue(context, .FontStyle, styleVal))
        }
        if includeCaps {
            if includeStyle {
                appendASCIIByte(&builder, 0x20)
            }
            builder.append(keywordString(capsKeyword))
        }
        if includeWeight {
            if includeStyle || includeCaps {
                appendASCIIByte(&builder, 0x20)
            }
            builder.append(WebCore.serializeLonghandValue(context, .FontWeight, weightVal))
        }
        if includeWidth {
            if includeStyle || includeCaps || includeWeight {
                appendASCIIByte(&builder, 0x20)
            }
            builder.append(keywordString(widthKeyword))
        }
        if includeStyle || includeCaps || includeWeight || includeWidth {
            appendASCIIByte(&builder, 0x20)
        }
        builder.append(WebCore.serializeLonghandValue(context, .FontSize, sizeVal))
        if includeLineHeight {
            appendSlash(&builder)
            builder.append(WebCore.serializeLonghandValue(context, .LineHeight, lineHeightVal))
        }
        appendASCIIByte(&builder, 0x20)
        builder.append(WebCore.serializeLonghandValue(context, .FontFamily, familyVal))
        return WebCore.cssomStringOf(&builder)
    }

    func serializeFontSynthesis() -> WTF.String {
        // font-synthesis: none | [ weight || style || small-caps ]
        assert(length == 3)

        let bits = (!isLonghandValueNone(longhandIndex(0, .FontSynthesisWeight)) ? 4 : 0)
            | (!isLonghandValueNone(longhandIndex(1, .FontSynthesisStyle)) ? 2 : 0)
            | (!isLonghandValueNone(longhandIndex(2, .FontSynthesisSmallCaps)) ? 1 : 0)

        switch bits {
        case 0b000: return keywordString(.None)
        case 0b001: return keywordString(.SmallCaps)
        case 0b010: return keywordString(.Style)
        case 0b011:
            let bytes: InlineArray<16, UInt8> = [0x73, 0x74, 0x79, 0x6C, 0x65, 0x20, 0x73, 0x6D, 0x61, 0x6C, 0x6C, 0x2D, 0x63, 0x61, 0x70, 0x73]
            return WTF.String(WTF.latin1CharactersOfBytes(bytes.span))
        case 0b100: return keywordString(.Weight)
        case 0b101:
            let bytes: InlineArray<17, UInt8> = [0x77, 0x65, 0x69, 0x67, 0x68, 0x74, 0x20, 0x73, 0x6D, 0x61, 0x6C, 0x6C, 0x2D, 0x63, 0x61, 0x70, 0x73]
            return WTF.String(WTF.latin1CharactersOfBytes(bytes.span))
        case 0b110:
            let bytes: InlineArray<12, UInt8> = [0x77, 0x65, 0x69, 0x67, 0x68, 0x74, 0x20, 0x73, 0x74, 0x79, 0x6C, 0x65]
            return WTF.String(WTF.latin1CharactersOfBytes(bytes.span))
        case 0b111:
            let bytes: InlineArray<23, UInt8> = [0x77, 0x65, 0x69, 0x67, 0x68, 0x74, 0x20, 0x73, 0x74, 0x79, 0x6C, 0x65, 0x20, 0x73, 0x6D, 0x61, 0x6C, 0x6C, 0x2D, 0x63, 0x61, 0x70, 0x73]
            return WTF.String(WTF.latin1CharactersOfBytes(bytes.span))
        default:
            assertionFailure()
            return WTF.String()
        }
    }

    func serializeFontVariant(context: WebCore.CSS.SerializationContext) -> WTF.String {
        // font-variant cannot represent "font-variant-ligatures: none" alongside any other non-normal longhand.
        if isLonghandValueNone(longhandIndex(0, .FontVariantLigatures)) {
            for index in 0..<length {
                if longhandProperty(index) != .FontVariantLigatures
                    && !isLonghandInitialValue(index)
                    && !isSystemFontShorthand(WebCore.valueID(longhandValue(index)))
                {
                    return WTF.String()
                }
            }
        }

        // Per CSSOM §6.7.2, a shorthand serializes its longhand declarations. Longhands implicitly set
        // by a system font shorthand (e.g. `font: menu`) are not font-variant declarations, so skip their
        // sentinel values so explicitly-set ones surface
        // (e.g. `font: menu; font-variant-numeric: tabular-nums` serializes as `tabular-nums`).
        var builder = WTF.StringBuilder()
        var wroteAny = false
        var allSystemFont = true
        for index in 0..<length {
            if isSystemFontShorthand(WebCore.valueID(longhandValue(index))) {
                continue
            }
            allSystemFont = false
            if !isLonghandInitialValue(index) {
                if wroteAny {
                    appendASCIIByte(&builder, 0x20)
                }
                builder.append(serializeLonghandValue(index, context: context))
                wroteAny = true
            }
        }
        if allSystemFont {
            return WTF.String()
        }
        return wroteAny ? WebCore.cssomStringOf(&builder) : keywordString(.Normal)
    }

    // MARK: - Grid Shorthands

    func serializeGrid(context: WebCore.CSS.SerializationContext) -> WTF.String {
        assert(length == 6)

        let rowsIndex = longhandIndex(0, .GridTemplateRows)
        let columnsIndex = longhandIndex(1, .GridTemplateColumns)
        let areasIndex = longhandIndex(2, .GridTemplateAreas)
        let autoFlowIndex = longhandIndex(3, .GridAutoFlow)
        let autoRowsIndex = longhandIndex(4, .GridAutoRows)
        let autoColumnsIndex = longhandIndex(5, .GridAutoColumns)

        let autoColumns = longhandValue(autoColumnsIndex)
        let autoRows = longhandValue(autoRowsIndex)
        let autoFlow = longhandValue(autoFlowIndex)

        if WebCore.gridTrackSizesIsAuto(autoColumns)
            && WebCore.gridTrackSizesIsAuto(autoRows)
            && WebCore.gridAutoFlowIsRow(autoFlow)
        {
            return serializeGridTemplate(context: context)
        }

        if !isLonghandValueNone(areasIndex) {
            return WTF.String()
        }

        let rows = longhandValue(rowsIndex)
        let columns = longhandValue(columnsIndex)
        let autoFlowContainsDense = WebCore.gridAutoFlowContains(autoFlow, .Dense)
        let denseBytes: InlineArray<6, UInt8> = [0x20, 0x64, 0x65, 0x6E, 0x73, 0x65] // " dense"

        if WebCore.gridAutoFlowContains(autoFlow, .Column) {
            if !WebCore.gridTrackSizesIsAuto(autoRows) || !WebCore.gridTemplateListIsNone(columns) {
                return WTF.String()
            }

            let slashAutoFlowBytes: InlineArray<12, UInt8> = [0x20, 0x2F, 0x20, 0x61, 0x75, 0x74, 0x6F, 0x2D, 0x66, 0x6C, 0x6F, 0x77]
            var builder = WTF.StringBuilder()
            builder.reserveCapacity(32)
            builder.append(serializeLonghandValue(rowsIndex, context: context))
            appendASCIIBytes(&builder, slashAutoFlowBytes.span)
            if autoFlowContainsDense {
                appendASCIIBytes(&builder, denseBytes.span)
            }
            if !WebCore.gridTrackSizesIsAuto(autoColumns) {
                appendASCIIByte(&builder, 0x20)
                builder.append(serializeLonghandValue(autoColumnsIndex, context: context))
            }
            return WebCore.cssomStringOf(&builder)
        }

        if !WebCore.gridAutoFlowContains(autoFlow, .Row) && !autoFlowContainsDense {
            return WTF.String()
        }
        if !WebCore.gridTrackSizesIsAuto(autoColumns) || !WebCore.gridTemplateListIsNone(rows) {
            return WTF.String()
        }

        let autoFlowBytes: InlineArray<9, UInt8> = [0x61, 0x75, 0x74, 0x6F, 0x2D, 0x66, 0x6C, 0x6F, 0x77]
        var builder = WTF.StringBuilder()
        builder.reserveCapacity(32)
        appendASCIIBytes(&builder, autoFlowBytes.span)
        if autoFlowContainsDense {
            appendASCIIBytes(&builder, denseBytes.span)
        }
        if !WebCore.gridTrackSizesIsAuto(autoRows) {
            appendASCIIByte(&builder, 0x20)
            builder.append(serializeLonghandValue(autoRowsIndex, context: context))
        }
        appendSlash(&builder)
        builder.append(serializeLonghandValue(columnsIndex, context: context))
        return WebCore.cssomStringOf(&builder)
    }

    func serializeGridArea(context: WebCore.CSS.SerializationContext) -> WTF.String {
        assert(length == 4)
        var longhandsToSerialize = 4
        if WebCore.canOmitTrailingGridAreaValue(longhandValue(1), longhandValue(3)) {
            longhandsToSerialize -= 1
            if WebCore.canOmitTrailingGridAreaValue(longhandValue(0), longhandValue(2)) {
                longhandsToSerialize -= 1
                if WebCore.canOmitTrailingGridAreaValue(longhandValue(0), longhandValue(1)) {
                    longhandsToSerialize -= 1
                }
            }
        }
        return serializeLonghands(lengthLimit: longhandsToSerialize, separator: .slash, context: context)
    }

    func serializeGridRowColumn(context: WebCore.CSS.SerializationContext) -> WTF.String {
        assert(length == 2)
        let count = WebCore.canOmitTrailingGridAreaValue(longhandValue(0), longhandValue(1)) ? 1 : 2
        return serializeLonghands(lengthLimit: count, separator: .slash, context: context)
    }

    func serializeGridTemplate(context: WebCore.CSS.SerializationContext) -> WTF.String {
        assert(length >= 3)

        let rowsIndex = longhandIndex(0, .GridTemplateRows)
        let columnsIndex = longhandIndex(1, .GridTemplateColumns)
        let areasIndex = longhandIndex(2, .GridTemplateAreas)

        let rowsValue = longhandValue(rowsIndex)
        let columnsValue = longhandValue(columnsIndex)
        let areasValue = longhandValue(areasIndex)

        if !areasValue.isGridTemplateAreasValue() {
            if WebCore.gridTemplateListIsNone(rowsValue) && WebCore.gridTemplateListIsNone(columnsValue) {
                return keywordString(.None)
            }
            return serializeLonghands(lengthLimit: 2, separator: .slash, context: context)
        }

        // Depending on the values of grid-template-rows and grid-template-columns, we may not be able to completely
        // represent them in this version of the grid-template shorthand. We need to make sure that those values map to
        // a value the syntax supports.
        let isColumnsNone = WebCore.gridTemplateListIsNone(columnsValue)
        if !isColumnsNone && !WebCore.cssomIsValidExplicitGridTrackList(columnsValue) {
            return WTF.String()
        }

        // Make sure the longhands can be expressed in this version of the shorthand.
        let serializedRows = WebCore.cssomSerializeGridTemplateAreasRows(context, rowsValue, areasValue)
        if serializedRows.isNull() {
            return WTF.String()
        }

        if isColumnsNone {
            return serializedRows
        }

        return join2Slash(serializedRows, serializeLonghandValue(columnsIndex, context: context))
    }

    // MARK: - Offset, PositionTry, HyphenateLimitChars, LineClamp, Text, WhiteSpace, AnimationRange

    func serializeOffset(context: WebCore.CSS.SerializationContext) -> WTF.String {
        let positionIndex = longhandIndex(0, .OffsetPosition)
        let pathIndex = longhandIndex(1, .OffsetPath)
        let distanceIndex = longhandIndex(2, .OffsetDistance)
        let rotateIndex = longhandIndex(3, .OffsetRotate)
        let anchorIndex = longhandIndex(4, .OffsetAnchor)

        let includeDistance = !isLonghandInitialValue(distanceIndex)
        let includeRotate = !isLonghandInitialValue(rotateIndex)
        let includePath = includeDistance || includeRotate || !isLonghandInitialValue(pathIndex)
        let includePosition = !includePath || !isLonghandInitialValue(positionIndex)
        let includeAnchor = !isLonghandInitialValue(anchorIndex)

        if !includeDistance && !includeRotate && !includeAnchor {
            if includePosition && includePath {
                return serializeLonghands(lengthLimit: 2, separator: .space, context: context)
            }
            if includePosition {
                return serializeLonghandValue(positionIndex, context: context)
            }
            assert(includePath)
            return serializeLonghandValue(pathIndex, context: context)
        }

        var builder = WTF.StringBuilder()
        if includePosition {
            builder.append(serializeLonghandValue(positionIndex, context: context))
        }
        if includePath {
            if includePosition {
                appendASCIIByte(&builder, 0x20)
            }
            builder.append(serializeLonghandValue(pathIndex, context: context))
        }
        if includeDistance {
            appendASCIIByte(&builder, 0x20)
            builder.append(serializeLonghandValue(distanceIndex, context: context))
        }
        if includeRotate {
            appendASCIIByte(&builder, 0x20)
            builder.append(serializeLonghandValue(rotateIndex, context: context))
        }
        if includeAnchor {
            appendSlash(&builder)
            builder.append(serializeLonghandValue(anchorIndex, context: context))
        }
        return WebCore.cssomStringOf(&builder)
    }

    func serializePositionTry(context: WebCore.CSS.SerializationContext) -> WTF.String {
        let positionTryOrderIndex = longhandIndex(0, .PositionTryOrder)
        let positionTryFallbacksIndex = longhandIndex(1, .PositionTryFallbacks)

        let fallbacks = serializeLonghandValue(positionTryFallbacksIndex, context: context)
        if isLonghandInitialValue(positionTryOrderIndex) {
            return fallbacks
        }

        return join2(serializeLonghandValue(positionTryOrderIndex, context: context), fallbacks)
    }

    func serializeHyphenateLimitChars(context: WebCore.CSS.SerializationContext) -> WTF.String {
        assert(length == 3)

        let total = serializeLonghandValue(0, context: context)
        let before = serializeLonghandValue(1, context: context)
        let after = serializeLonghandValue(2, context: context)

        let showAfter = !stringsEqual(after, before)
        let showBefore = showAfter || !isLonghandValueID(1, .Auto)

        if showAfter {
            return join3(total, before, after)
        }
        if showBefore {
            return join2(total, before)
        }
        return total
    }

    func serializeLineClamp(context: WebCore.CSS.SerializationContext) -> WTF.String {
        if isLonghandInitialValue(0) && isLonghandInitialValue(1) && isLonghandInitialValue(2) {
            return keywordString(.None)
        }

        var builder = WTF.StringBuilder()
        builder.append(serializeLonghandValue(0, context: context))
        if longhandValueID(1) != .Ellipsis {
            appendASCIIByte(&builder, 0x20)
            builder.append(serializeLonghandValue(1, context: context))
        }
        if longhandValueID(2) == .WebkitLegacy {
            appendASCIIByte(&builder, 0x20)
            builder.append(serializeLonghandValue(2, context: context))
        }
        return WebCore.cssomStringOf(&builder)
    }

    func serializeLegacyLineClamp(context: WebCore.CSS.SerializationContext) -> WTF.String {
        if isLonghandInitialValue(0) && isLonghandInitialValue(1) {
            return keywordString(.None)
        }
        return serializeLonghands(lengthLimit: 1, separator: .space, context: context)
    }

    func serializeTextBox(context: WebCore.CSS.SerializationContext) -> WTF.String {
        let textBoxTrim = longhandValueID(0)
        let textBoxEdge = longhandValue(longhandIndex(1, .TextBoxEdge))
        let textBoxEdgeIsAuto = WebCore.valueID(textBoxEdge) == .Auto

        if textBoxTrim == .None && textBoxEdgeIsAuto {
            return keywordString(.Normal)
        }
        if textBoxEdgeIsAuto {
            return keywordString(textBoxTrim)
        }
        if textBoxTrim == .TrimBoth {
            return textBoxEdge.cssText(context)
        }

        return join2(keywordString(textBoxTrim), textBoxEdge.cssText(context))
    }

    func serializeTextWrap() -> WTF.String {
        let mode = longhandValueID(0)
        let style = longhandValueID(1)

        if style == .Auto {
            return keywordString(mode)
        }
        if mode == .Wrap {
            return keywordString(style)
        }

        return join2(keywordString(mode), keywordString(style))
    }

    func serializeSingleAnimationRange(
        _ value: WebCore.CSSValue,
        isStart: Bool,
        startValueID: WebCore.CSSValueID = .Invalid,
        context: WebCore.CSS.SerializationContext
    ) -> WTF.String {
        if value.isPair() {
            let first = value.first()
            let second = value.second()
            let firstID = WebCore.valueID(first)
            let isSameNameAsStart = firstID == startValueID
            let isDefaultValue = WebCore.cssomIsDefaultAnimationRangeOffset(second, isStart)
            if isDefaultValue && (isStart || !isSameNameAsStart) {
                return keywordString(firstID)
            }
            return value.cssText(context)
        }
        if value.isPrimitiveValue() {
            if WebCore.cssomIsAnimationRangeOffset(value) {
                return value.cssText(context)
            }
        } else {
            let keywordID = WebCore.valueID(value)
            if keywordID != .Invalid {
                let isNormal = keywordID == .Normal
                let isSameNameAsStart = keywordID == startValueID
                if isStart || (!isNormal && !isSameNameAsStart) {
                    return keywordString(keywordID)
                }
            }
        }
        return cssomEmptyWTFString()
    }

    func serializeAnimationRange(context: WebCore.CSS.SerializationContext) -> WTF.String {
        let startValue = longhandValue(0)
        let endValue = longhandValue(1)
        let startListLength = cssValueListLengthOrNegativeOne(startValue)
        let endListLength = cssValueListLengthOrNegativeOne(endValue)

        if startListLength >= 0 && endListLength >= 0 {
            if startListLength != endListLength {
                return cssomEmptyWTFString()
            }

            var builder = WTF.StringBuilder()
            let count = Int(startListLength)
            builder.reserveCapacity(UInt32(count * 16))
            for index in 0..<count {
                let start = WebCore.cssomCSSValueListItemAt(startValue, UInt32(index)).get()
                let end = WebCore.cssomCSSValueListItemAt(endValue, UInt32(index)).get()
                let startID = start.isPair()
                    ? WebCore.valueID(start.first())
                    : WebCore.valueID(start)

                let serializedStart = serializeSingleAnimationRange(start, isStart: true, context: context)
                let serializedEnd = serializeSingleAnimationRange(end, isStart: false, startValueID: startID, context: context)
                builder.append(serializedStart)
                if !serializedEnd.isEmpty() {
                    appendASCIIByte(&builder, 0x20)
                    builder.append(serializedEnd)
                }
                if index < count - 1 {
                    appendCommaSpace(&builder)
                }
            }
            return WebCore.cssomStringOf(&builder)
        }

        let startID = startValue.isPair()
            ? WebCore.valueID(startValue.first())
            : WebCore.valueID(startValue)

        let serializedStart = serializeSingleAnimationRange(startValue, isStart: true, context: context)
        let serializedEnd = serializeSingleAnimationRange(endValue, isStart: false, startValueID: startID, context: context)
        if serializedEnd.isEmpty() {
            return serializedStart
        }

        return join2(serializedStart, serializedEnd)
    }

    func serializeWhiteSpace(context: WebCore.CSS.SerializationContext) -> WTF.String {
        let whiteSpaceCollapse = longhandValueID(0)
        let textWrapMode = longhandValueID(1)
        let hasInitialWhiteSpaceTrim = isLonghandValueNone(2)

        if hasInitialWhiteSpaceTrim {
            // Convert to backwards-compatible keywords if possible.
            if whiteSpaceCollapse == .Collapse && textWrapMode == .Wrap {
                return keywordString(.Normal)
            }
            if whiteSpaceCollapse == .Preserve && textWrapMode == .Nowrap {
                return keywordString(.Pre)
            }
            if whiteSpaceCollapse == .Preserve && textWrapMode == .Wrap {
                return keywordString(.PreWrap)
            }
            if whiteSpaceCollapse == .PreserveBreaks && textWrapMode == .Wrap {
                return keywordString(.PreLine)
            }

            // Omit default longhand values.
            if whiteSpaceCollapse == .Collapse {
                return keywordString(textWrapMode)
            }
            if textWrapMode == .Wrap {
                return keywordString(whiteSpaceCollapse)
            }

            return join2(keywordString(whiteSpaceCollapse), keywordString(textWrapMode))
        }

        // white-space-trim has a non-initial value, so the backwards-compatible keywords don't apply.
        // Omit default longhand values.
        if whiteSpaceCollapse == .Collapse && textWrapMode == .Wrap {
            return serializeLonghandValue(2, context: context)
        }
        if whiteSpaceCollapse == .Collapse {
            return join2(keywordString(textWrapMode), serializeLonghandValue(2, context: context))
        }
        if textWrapMode == .Wrap {
            return join2(keywordString(whiteSpaceCollapse), serializeLonghandValue(2, context: context))
        }

        return join3(keywordString(whiteSpaceCollapse), keywordString(textWrapMode), serializeLonghandValue(2, context: context))
    }
}

// MARK: - Common Serialization Checks

private enum ShorthandSubstitutionState {
    case unset
    case notFromShorthand
    case fromShorthand(WebCore.CSSValue)
}

// MARK: - Internal & C++ Entry Points

/// Serializes `shorthandID` from `properties` using `context`.
/// `context` is the caller's const `CSS::SerializationContext` reference, accessed synchronously
/// with no escape.
internal func cssomSerializeShorthandProperties(
    _ context: WebCore.CSS.SerializationContext,
    _ properties: borrowing WebCore.StyleProperties,
    _ shorthandID: WebCore.CSSPropertyID
) -> WTF.String {
    let shorthand = WebCore.CSSOMShorthand(id: shorthandID)
    let props: Span<WebCore.CSSPropertyID> = shorthand.properties()
    let shorthandLength = props.count
    assert(shorthandLength > 0)
    assert(shorthandLength <= maxShorthandLength || shorthandID == .All)

    // Fast-fail on longhand 0 miss before initializing stack state.
    let firstLonghand = props[0]
    let firstPropertyIndex = properties.findPropertyIndex(firstLonghand)
    if firstPropertyIndex == -1 && !WebCore.isInternal(firstLonghand) {
        return WTF.String()
    }

    var propertyIndices: [18 of Int32] = [-1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1]
    var specialKeyword: WebCore.CSSValueID? = nil
    var allSpecialKeywords = true
    var importance: Bool? = nil
    var substitutionState = ShorthandSubstitutionState.unset

    for index in 0..<shorthandLength {
        let longhand = props[index]

        let propertyIndex = index == 0 ? firstPropertyIndex : properties.findPropertyIndex(longhand)
        if propertyIndex == -1 {
            // Internal-only longhands can never be set (or removed) independently through the
            // CSSOM, so a shorthand containing one should never fail to serialize purely because
            // it happens to be absent from the property set — treat it as if it were present and
            // set to its initial value instead.
            if WebCore.isInternal(longhand) {
                continue
            }
            return WTF.String()
        }

        let header = WebCore.cssomStylePropertyHeaderAt(properties, UInt32(propertyIndex))

        // Don't serialize if longhands have different importance.
        if let existingImportance = importance, existingImportance != header.isImportant {
            return WTF.String()
        }
        importance = header.isImportant

        guard let value = WebCore.cssomStylePropertyValueAt(properties, UInt32(propertyIndex)).get() else {
            return WTF.String()
        }

        // Don't serialize if longhands have different CSS-wide keywords.
        let keyword = WebCore.valueID(value)
        if !isCSSWideKeyword(keyword) || value.isImplicitInitialValue() {
            if specialKeyword != nil {
                return WTF.String()
            }
            allSpecialKeywords = false
        } else {
            if !allSpecialKeywords {
                return WTF.String()
            }
            if let existingKeyword = specialKeyword, existingKeyword != keyword {
                return WTF.String()
            }
            specialKeyword = keyword
            continue
        }

        // Don't serialize if any longhand was set to a variable or substitution function.
        if value.isSubstitutionValue() {
            return WTF.String()
        }

        // Don't serialize if any longhand was set by a different shorthand.
        let shorthandSubPropertyID: WebCore.CSSPropertyID = header.isShorthandSubstitution
            ? WebCore.cssomShorthandSubstitutionPropertyID(value)
            : .Invalid
        let isFromShorthand = shorthandSubPropertyID != .Invalid
        if isFromShorthand && shorthandSubPropertyID != shorthandID {
            return WTF.String()
        }

        // Don't serialize if longhands are inconsistent about whether they were set by the shorthand.
        switch substitutionState {
        case .unset:
            substitutionState = isFromShorthand ? .fromShorthand(value) : .notFromShorthand
        case .notFromShorthand:
            if isFromShorthand {
                return WTF.String()
            }
        case .fromShorthand:
            if !isFromShorthand {
                return WTF.String()
            }
        }

        if shorthandID != .All {
            propertyIndices[index] = Int32(propertyIndex)
        }
    }

    if let specialKeyword {
        return keywordString(properties, specialKeyword)
    }
    if case .fromShorthand(let shorthandSubValue) = substitutionState {
        return WebCore.cssomShorthandSubstitutionCSSText(context, shorthandSubValue)
    }
    if shorthandID == .All {
        return WTF.String()
    }

    let serializer = ShorthandSerializer(
        context: context,
        shorthandID: shorthandID,
        length: shorthandLength,
        longhandProperties: props,
        source: StylePropertiesValueSource(properties: properties, propertyIndices: propertyIndices.span)
    )
    return serializer.serialize(context: context)
}

/// Serializes `shorthandID` from pre-extracted `Style::Extractor` longhand values in `input` using `context`.
/// `context` is the caller's const `CSS::SerializationContext` reference and `input` is a stack-local
/// `CSSOMShorthandExtractorInput` (non-Sendable, non-trivial destructor) created exclusively inside
/// `serializeShorthandValue(..., const Style::Extractor&, ...)`; neither escapes.
@_expose(Cxx)
public func cssomSerializeShorthandExtractor(
    _ context: WebCore.CSS.SerializationContext,
    _ input: borrowing WebCore.CSSOMShorthandExtractorInput,
    _ shorthandID: WebCore.CSSPropertyID
) -> WTF.String {
    let count = Int(input.count())
    assert(count > 0 && count <= maxShorthandLength)
    assert(shorthandID != .All)

    let shorthand = WebCore.CSSOMShorthand(id: shorthandID)
    let props: Span<WebCore.CSSPropertyID> = shorthand.properties()
    assert(props.count == count)

    let serializer = ShorthandSerializer(
        context: context,
        shorthandID: shorthandID,
        length: count,
        longhandProperties: props,
        source: ExtractorValueSource(input: copy input)
    )

    return serializer.serialize(context: context)
}
