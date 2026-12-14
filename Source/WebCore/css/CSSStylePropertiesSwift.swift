// Copyright (C) 2025 Samuel Weinig <sam@webkit.org>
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
// THIS SOFTWARE IS PROVIDED BY APPLE INC. ``AS IS'' AND ANY
// EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
// IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR
// PURPOSE ARE DISCLAIMED.  IN NO EVENT SHALL APPLE INC. OR
// CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL,
// EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO,
// PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR
// PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY
// OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
// (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
// OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.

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

// MARK: - Constants & ASCII Helpers

private enum PropertyNamePrefix {
    case none
    case epub
    case webKit
}

private let cssPropertyNameBufferCapacity = 128

private func cssomImportantWTFString() -> WTF.String {
    let bytes: InlineArray<9, UInt8> = [0x69, 0x6D, 0x70, 0x6F, 0x72, 0x74, 0x61, 0x6E, 0x74] // "important"
    return WTF.String(WTF.latin1CharactersOfBytes(bytes.span))
}

@inline(always)
private func isASCII(_ c: UInt16) -> Bool {
    c < 0x80
}

@inline(always)
private func isASCIIUpper(_ c: UInt16) -> Bool {
    c >= 0x41 && c <= 0x5A
}

@inline(always)
private func toASCIILower(_ c: UInt16) -> UInt16 {
    isASCIIUpper(c) ? (c | 0x20) : c
}

@inline(always)
private func stringValue(_ atom: WTF.AtomString) -> WTF.String {
    var copy = atom
    return copy.releaseString()
}

@inline(always)
private func codeUnitAt(_ string: borrowing WTF.String, _ index: Int) -> UInt16 {
    if string.is8Bit() {
        let span: Span<WTF.Latin1Character> = string.span8()
        return UInt16(span[index].value)
    }
    let span: Span<UInt16> = string.checkedSpan16()
    return span[index]
}

@inline(always)
private func equalsImportantIgnoringASCIICase(_ string: borrowing WTF.String) -> Bool {
    // "important"
    guard string.length() == 9 else {
        return false
    }
    if string.is8Bit() {
        let s: Span<WTF.Latin1Character> = string.span8()
        return (s[0].value | 0x20) == 0x69
            && (s[1].value | 0x20) == 0x6D
            && (s[2].value | 0x20) == 0x70
            && (s[3].value | 0x20) == 0x6F
            && (s[4].value | 0x20) == 0x72
            && (s[5].value | 0x20) == 0x74
            && (s[6].value | 0x20) == 0x61
            && (s[7].value | 0x20) == 0x6E
            && (s[8].value | 0x20) == 0x74
    }
    let u: Span<UInt16> = string.checkedSpan16()
    return (u[0] | 0x20) == 0x69
        && (u[1] | 0x20) == 0x6D
        && (u[2] | 0x20) == 0x70
        && (u[3] | 0x20) == 0x6F
        && (u[4] | 0x20) == 0x72
        && (u[5] | 0x20) == 0x74
        && (u[6] | 0x20) == 0x61
        && (u[7] | 0x20) == 0x6E
        && (u[8] | 0x20) == 0x74
}

@inline(always)
private func isCustomPropertyName(_ propertyName: borrowing WTF.String) -> Bool {
    guard propertyName.length() > 2 else {
        return false
    }
    if propertyName.is8Bit() {
        let span: Span<WTF.Latin1Character> = propertyName.span8()
        return span[0].value == 0x2D && span[1].value == 0x2D
    }
    let span: Span<UInt16> = propertyName.checkedSpan16()
    return span[0] == 0x2D && span[1] == 0x2D
}

private func propertyCSSNameAt(_ properties: borrowing WebCore.StyleProperties, _ index: UInt32) -> WTF.String {
    let propertyID = WebCore.cssomStylePropertyHeaderAt(properties, index).id
    if propertyID == .Custom {
        if let value = WebCore.cssomStylePropertyValueAt(properties, index).get() {
            return stringValue(WebCore.cssomCustomPropertyName(value))
        }
        return WTF.String()
    }
    // `page-size` is stored under its own id but exposed to authors as `size`.
    if propertyID == .PageSize {
        return WebCore.cssomName(properties, WebCore.CSSPropertyID.Size.rawValue, 2)
    }
    return WebCore.cssomName(properties, propertyID.rawValue, 2)
}

// MARK: - JavaScript & IDL Property Name Resolution

private func matchesCSSPropertyNamePrefix(
    _ propertyName: borrowing WTF.String,
    length: Int,
    prefix: Swift.String
) -> Bool {
    let prefixBytes = prefix.utf8
    let prefixLength = prefixBytes.count
    // The prefix within the property name must be followed by a capital letter.
    // Other characters in the prefix within the property name must be lowercase.
    if length < prefixLength + 1 {
        return false
    }
    var index = 1
    var byteIndex = prefixBytes.index(after: prefixBytes.startIndex)
    while index < prefixLength {
        if codeUnitAt(propertyName, index) != UInt16(prefixBytes[byteIndex]) {
            return false
        }
        index += 1
        byteIndex = prefixBytes.index(after: byteIndex)
    }
    return isASCIIUpper(codeUnitAt(propertyName, prefixLength))
}

private func propertyNamePrefix(_ propertyName: borrowing WTF.String, length: Int) -> PropertyNamePrefix {
    // First character of the prefix within the property name may be upper or lowercase.
    let firstChar = toASCIILower(codeUnitAt(propertyName, 0))
    switch firstChar {
    case 0x65: // 'e'
        if matchesCSSPropertyNamePrefix(propertyName, length: length, prefix: "epub") {
            return .epub
        }
    case 0x77: // 'w'
        if matchesCSSPropertyNamePrefix(propertyName, length: length, prefix: "webkit") {
            return .webKit
        }
    default:
        break
    }
    return .none
}

private func writePrefix(_ buffer: inout InlineArray<128, UInt8>, _ outputLength: inout Int, _ literal: Swift.String) {
    for byte in literal.utf8 {
        buffer[outputLength] = byte
        outputLength += 1
    }
}

// FIXME: Move into @implementation on CSSStyleProperties once the AtomString property-name cache lives in Swift.
@_expose(Cxx)
public func cssomParseJavaScriptCSSPropertyName(_ propertyName: consuming WTF.AtomString) -> WebCore.CSSPropertyID {
    let nameString = stringValue(propertyName)
    let length = Int(nameString.length())
    if length == 0 {
        return .Invalid
    }

    let maxOutputLength = Int(WebCore.maxCSSPropertyNameLength) - 1
    precondition(maxOutputLength <= cssPropertyNameBufferCapacity)
    var buffer = InlineArray<128, UInt8>(repeating: 0)
    var outputLength = 0

    var index = 0
    switch propertyNamePrefix(nameString, length: length) {
    case .none:
        if isASCIIUpper(codeUnitAt(nameString, 0)) {
            return .Invalid
        }
    case .epub:
        writePrefix(&buffer, &outputLength, "-epub-")
        index += 4
    case .webKit:
        writePrefix(&buffer, &outputLength, "-webkit-")
        index += 6
    }

    let firstUnit = toASCIILower(codeUnitAt(nameString, index))
    index += 1
    if firstUnit == 0 || !isASCII(firstUnit) {
        return .Invalid // illegal character
    }
    buffer[outputLength] = UInt8(firstUnit)
    outputLength += 1

    if length - index > maxOutputLength - outputLength {
        return .Invalid
    }

    while index < length {
        let c = codeUnitAt(nameString, index)
        if c == 0 || !isASCII(c) {
            return .Invalid // illegal character
        }
        if isASCIIUpper(c) {
            if length - index + 1 > maxOutputLength - outputLength {
                return .Invalid
            }
            buffer[outputLength] = 0x2D // '-'
            buffer[outputLength + 1] = UInt8(c | 0x20)
            outputLength += 2
        } else {
            buffer[outputLength] = UInt8(c)
            outputLength += 1
        }
        index += 1
    }

    let lowered = WTF.String(WTF.latin1CharactersOfBytes(buffer.span.extracting(0..<outputLength)))
    return WebCore.cssomFindCSSProperty(lowered)
}

// FIXME: Move into @implementation on CSSStyleProperties once the AtomString IDL attribute caches live in Swift.
@_expose(Cxx)
public func cssomLookupCSSPropertyFromIDLAttribute(
    _ mode: UInt8,
    _ attribute: consuming WTF.AtomString
) -> WebCore.CSSPropertyID {
    let attributeString = stringValue(attribute)
    let length = Int(attributeString.length())
    let maxBufferLength = Int(WebCore.maxCSSPropertyNameLength)
    precondition(maxBufferLength <= cssPropertyNameBufferCapacity)

    var outputBuffer = InlineArray<128, UInt8>(repeating: 0)
    var outputIndex = 0

    if mode == 0 || mode == 1 {
        // Conversion is implementing the "IDL attribute to CSS property algorithm"
        // from https://drafts.csswg.org/cssom/#idl-attribute-to-css-property.
        if mode == 1 {
            if outputIndex >= maxBufferLength {
                return .Invalid
            }
            outputBuffer[outputIndex] = 0x2D // '-'
            outputIndex += 1
        }
        for index in 0..<length {
            let c = codeUnitAt(attributeString, index)
            if !isASCII(c) {
                return .Invalid
            }
            if isASCIIUpper(c) {
                if outputIndex + 2 > maxBufferLength {
                    return .Invalid
                }
                outputBuffer[outputIndex] = 0x2D // '-'
                outputBuffer[outputIndex + 1] = UInt8(c | 0x20)
                outputIndex += 2
            } else {
                if outputIndex >= maxBufferLength {
                    return .Invalid
                }
                outputBuffer[outputIndex] = UInt8(c)
                outputIndex += 1
            }
        }
    } else {
        for index in 0..<length {
            let c = codeUnitAt(attributeString, index)
            if !isASCII(c) || outputIndex >= maxBufferLength {
                return .Invalid
            }
            outputBuffer[outputIndex] = UInt8(c)
            outputIndex += 1
        }
    }

    let lowered = WTF.String(WTF.latin1CharactersOfBytes(outputBuffer.span.extracting(0..<outputIndex)))
    let id = WebCore.cssomFindCSSProperty(lowered)
    assert(id != .Invalid)
    return id
}

// MARK: - CSSStyleProperties Direct Implementations

extension WebCore.CSSStyleProperties {
    @cxx @implementation
    public func cssFloat() -> WTF.String {
        self.getPropertyValueInternal(.Float)
    }
}

// MARK: - PropertySetCSSStyleProperties Direct Implementations & Helpers

extension WebCore.PropertySetCSSStyleProperties {
    @cxx @implementation
    public override func length() -> UInt32 {
        let propertySet = WebCore.cssomPropertySetStylePropertiesMutableSet(self).get()
        let count = propertySet.propertyCount()
        var exposed: UInt32 = 0
        for index in 0..<count {
            if self.isExposed(WebCore.cssomStylePropertyHeaderAt(propertySet, index).id) {
                exposed += 1
            }
        }
        return exposed
    }

    @cxx @implementation
    public override func item(_ index: UInt32) -> WTF.String {
        let propertySet = WebCore.cssomPropertySetStylePropertiesMutableSet(self).get()
        let count = propertySet.propertyCount()
        if index >= count {
            return WTF.String()
        }
        var target = index
        var current: UInt32 = 0
        while current <= target && current < count {
            if !self.isExposed(WebCore.cssomStylePropertyHeaderAt(propertySet, current).id) {
                target += 1
            }
            current += 1
        }
        if target >= count {
            return WTF.String()
        }
        return propertyCSSNameAt(propertySet, target)
    }

    @cxx @implementation
    public override func cssText() -> WTF.String {
        let propertySet = WebCore.cssomPropertySetStylePropertiesMutableSet(self).get()
        let defaultContext = WebCore.CSS.SerializationContext()
        return cssomStylePropertiesAsText(propertySet, defaultContext)
    }

    @cxx @implementation
    public override func getPropertyValueInternal(_ propertyID: WebCore.CSSPropertyID) -> WTF.String {
        if !self.isExposed(propertyID) {
            return WTF.String()
        }
        let propertySet = WebCore.cssomPropertySetStylePropertiesMutableSet(self).get()
        let value = propertySet.getPropertyValue(propertyID)
        if !value.isEmpty() {
            return value
        }
        return WTF.String()
    }

    fileprivate func setCSSTextImpl(_ text: borrowing WTF.String) -> Bool {
        if !self.willMutate() {
            return false
        }
        let changed = WebCore.cssomPropertySetApplyMutation(self, .Invalid, WTF.String(), text, .No)
        self.didMutate(changed ? .PropertyChanged : .StyleAttributeChanged)
        return true
    }

    fileprivate func getPropertyValueImpl(_ propertyName: borrowing WTF.String) -> WTF.String {
        if isCustomPropertyName(propertyName) {
            let propertySet = WebCore.cssomPropertySetStylePropertiesMutableSet(self).get()
            return propertySet.getCustomPropertyValue(propertyName)
        }
        let propertyID = WebCore.cssomFindCSSProperty(propertyName)
        if !self.isExposed(propertyID) {
            return WTF.String()
        }
        let propertySet = WebCore.cssomPropertySetStylePropertiesMutableSet(self).get()
        let value = propertySet.getPropertyValue(propertyID)
        return !value.isEmpty() ? value : WTF.String()
    }

    fileprivate func getPropertyPriorityImpl(_ propertyName: borrowing WTF.String) -> WTF.String {
        if isCustomPropertyName(propertyName) {
            let propertySet = WebCore.cssomPropertySetStylePropertiesMutableSet(self).get()
            return propertySet.customPropertyIsImportant(propertyName)
                ? cssomImportantWTFString()
                : cssomEmptyWTFString()
        }
        let propertyID = WebCore.cssomFindCSSProperty(propertyName)
        if !self.isExposed(propertyID) {
            return cssomEmptyWTFString()
        }
        let propertySet = WebCore.cssomPropertySetStylePropertiesMutableSet(self).get()
        return propertySet.propertyIsImportant(propertyID)
            ? cssomImportantWTFString()
            : cssomEmptyWTFString()
    }

    fileprivate func getPropertyShorthandImpl(_ propertyName: borrowing WTF.String) -> WTF.String {
        let propertyID = WebCore.cssomFindCSSProperty(propertyName)
        if !self.isExposed(propertyID) {
            return WTF.String()
        }
        let propertySet = WebCore.cssomPropertySetStylePropertiesMutableSet(self).get()
        return propertySet.getPropertyShorthand(propertyID)
    }

    fileprivate func isPropertyImplicitImpl(_ propertyName: borrowing WTF.String) -> Bool {
        let propertySet = WebCore.cssomPropertySetStylePropertiesMutableSet(self).get()
        return propertySet.isPropertyImplicit(WebCore.cssomFindCSSProperty(propertyName))
    }

    fileprivate func setPropertyImpl(
        _ propertyName: borrowing WTF.String,
        _ value: borrowing WTF.String,
        _ priority: borrowing WTF.String
    ) -> Bool {
        let propertyID = isCustomPropertyName(propertyName)
            ? WebCore.CSSPropertyID.Custom
            : WebCore.cssomFindCSSProperty(propertyName)
        if !self.isExposed(propertyID) {
            return false
        }
        if !self.willMutate() {
            return false
        }

        let important: Bool
        if priority.isEmpty() {
            important = false
        } else if equalsImportantIgnoringASCIICase(priority) {
            important = true
        } else {
            return false
        }

        let isImportant: WebCore.IsImportant = important ? .Yes : .No
        let changed = WebCore.cssomPropertySetApplyMutation(self, propertyID, propertyName, value, isImportant)
        self.didMutate(changed ? .PropertyChanged : .NoChanges)
        return changed
    }

    fileprivate func removePropertyImpl(_ propertyName: borrowing WTF.String) -> WebCore.CSSOMRemovePropertyResult {
        var emptyResult = WebCore.CSSOMRemovePropertyResult()
        emptyResult.changed = false
        emptyResult.returnText = WTF.String()
        let propertyID = isCustomPropertyName(propertyName)
            ? WebCore.CSSPropertyID.Custom
            : WebCore.cssomFindCSSProperty(propertyName)
        if !self.isExposed(propertyID) {
            return emptyResult
        }
        if !self.willMutate() {
            return emptyResult
        }

        let result = WebCore.cssomPropertySetStylePropertiesApplyRemoveProperty(self, propertyID, propertyName)
        self.didMutate(result.changed ? .PropertyChanged : .NoChanges)
        return result
    }

    fileprivate func setPropertyInternalImpl(
        _ propertyID: WebCore.CSSPropertyID,
        _ value: borrowing WTF.String,
        _ important: WebCore.IsImportant
    ) -> Bool {
        if !self.willMutate() {
            return false
        }
        if !self.isExposed(propertyID) {
            return false
        }
        if WebCore.cssomPropertySetApplyMutation(self, propertyID, WTF.String(), value, important) {
            self.didMutate(.PropertyChanged)
            return true
        }
        self.didMutate(.NoChanges)
        return false
    }
}

// MARK: - PropertySetCSSStyleProperties C++ Entry Points

// FIXME: Replace these @_expose(Cxx) entry points with @implementation once ExceptionOr and StyleAttributeMutationScope import directly into Swift.
@_expose(Cxx)
public func cssomPropertySetStylePropertiesSetCSSText(
    _ declaration: WebCore.PropertySetCSSStyleProperties,
    _ text: consuming WTF.String
) -> Bool {
    declaration.setCSSTextImpl(text)
}

@_expose(Cxx)
public func cssomPropertySetStylePropertiesOp(
    _ declaration: WebCore.PropertySetCSSStyleProperties,
    _ propertyName: borrowing WTF.String,
    _ kind: UInt8
) -> WebCore.CSSOMRemovePropertyResult {
    var result = WebCore.CSSOMRemovePropertyResult()
    switch kind {
    case 0:
        result.returnText = declaration.getPropertyValueImpl(propertyName)
    case 1:
        result.returnText = declaration.getPropertyPriorityImpl(propertyName)
    case 2:
        result.returnText = declaration.getPropertyShorthandImpl(propertyName)
    case 3:
        result.changed = declaration.isPropertyImplicitImpl(propertyName)
    default:
        return declaration.removePropertyImpl(propertyName)
    }
    return result
}

@_expose(Cxx)
public func cssomPropertySetStylePropertiesSetProperty(
    _ declaration: WebCore.PropertySetCSSStyleProperties,
    _ propertyName: borrowing WTF.String,
    _ value: borrowing WTF.String,
    _ priority: consuming WTF.String
) -> Bool {
    declaration.setPropertyImpl(propertyName, value, priority)
}

@_expose(Cxx)
public func cssomPropertySetStylePropertiesSetPropertyInternal(
    _ declaration: WebCore.PropertySetCSSStyleProperties,
    _ propertyID: WebCore.CSSPropertyID,
    _ value: consuming WTF.String,
    _ important: WebCore.IsImportant
) -> Bool {
    declaration.setPropertyInternalImpl(propertyID, value, important)
}

// MARK: - PropertySetCSSDescriptors Private Accessor Helper

extension WebCore.PropertySetCSSDescriptors {
    fileprivate func propertyValueInternal(_ propertyID: WebCore.CSSPropertyID) -> WTF.String {
        self.getPropertyValueInternal(propertyID)
    }
}

// MARK: - CSSPositionTryDescriptors Direct Getters

extension WebCore.CSSPositionTryDescriptors {
    @cxx @implementation
    public func margin() -> WTF.String {
        self.propertyValueInternal(.Margin)
    }

    @cxx @implementation
    public func marginTop() -> WTF.String {
        self.propertyValueInternal(.MarginTop)
    }

    @cxx @implementation
    public func marginRight() -> WTF.String {
        self.propertyValueInternal(.MarginRight)
    }

    @cxx @implementation
    public func marginBottom() -> WTF.String {
        self.propertyValueInternal(.MarginBottom)
    }

    @cxx @implementation
    public func marginLeft() -> WTF.String {
        self.propertyValueInternal(.MarginLeft)
    }

    @cxx @implementation
    public func marginBlock() -> WTF.String {
        self.propertyValueInternal(.MarginBlock)
    }

    @cxx @implementation
    public func marginBlockStart() -> WTF.String {
        self.propertyValueInternal(.MarginBlockStart)
    }

    @cxx @implementation
    public func marginBlockEnd() -> WTF.String {
        self.propertyValueInternal(.MarginBlockEnd)
    }

    @cxx @implementation
    public func marginInline() -> WTF.String {
        self.propertyValueInternal(.MarginInline)
    }

    @cxx @implementation
    public func marginInlineStart() -> WTF.String {
        self.propertyValueInternal(.MarginInlineStart)
    }

    @cxx @implementation
    public func marginInlineEnd() -> WTF.String {
        self.propertyValueInternal(.MarginInlineEnd)
    }

    @cxx @implementation
    public func inset() -> WTF.String {
        self.propertyValueInternal(.Inset)
    }

    @cxx @implementation
    public func insetBlock() -> WTF.String {
        self.propertyValueInternal(.InsetBlock)
    }

    @cxx @implementation
    public func insetBlockStart() -> WTF.String {
        self.propertyValueInternal(.InsetBlockStart)
    }

    @cxx @implementation
    public func insetBlockEnd() -> WTF.String {
        self.propertyValueInternal(.InsetBlockEnd)
    }

    @cxx @implementation
    public func insetInline() -> WTF.String {
        self.propertyValueInternal(.InsetInline)
    }

    @cxx @implementation
    public func insetInlineStart() -> WTF.String {
        self.propertyValueInternal(.InsetInlineStart)
    }

    @cxx @implementation
    public func insetInlineEnd() -> WTF.String {
        self.propertyValueInternal(.InsetInlineEnd)
    }

    @cxx @implementation
    public func top() -> WTF.String {
        self.propertyValueInternal(.Top)
    }

    @cxx @implementation
    public func left() -> WTF.String {
        self.propertyValueInternal(.Left)
    }

    @cxx @implementation
    public func right() -> WTF.String {
        self.propertyValueInternal(.Right)
    }

    @cxx @implementation
    public func bottom() -> WTF.String {
        self.propertyValueInternal(.Bottom)
    }

    @cxx @implementation
    public func width() -> WTF.String {
        self.propertyValueInternal(.Width)
    }

    @cxx @implementation
    public func minWidth() -> WTF.String {
        self.propertyValueInternal(.MinWidth)
    }

    @cxx @implementation
    public func maxWidth() -> WTF.String {
        self.propertyValueInternal(.MaxWidth)
    }

    @cxx @implementation
    public func height() -> WTF.String {
        self.propertyValueInternal(.Height)
    }

    @cxx @implementation
    public func minHeight() -> WTF.String {
        self.propertyValueInternal(.MinHeight)
    }

    @cxx @implementation
    public func maxHeight() -> WTF.String {
        self.propertyValueInternal(.MaxHeight)
    }

    @cxx @implementation
    public func blockSize() -> WTF.String {
        self.propertyValueInternal(.BlockSize)
    }

    @cxx @implementation
    public func minBlockSize() -> WTF.String {
        self.propertyValueInternal(.MinBlockSize)
    }

    @cxx @implementation
    public func maxBlockSize() -> WTF.String {
        self.propertyValueInternal(.MaxBlockSize)
    }

    @cxx @implementation
    public func inlineSize() -> WTF.String {
        self.propertyValueInternal(.InlineSize)
    }

    @cxx @implementation
    public func minInlineSize() -> WTF.String {
        self.propertyValueInternal(.MinInlineSize)
    }

    @cxx @implementation
    public func maxInlineSize() -> WTF.String {
        self.propertyValueInternal(.MaxInlineSize)
    }

    @cxx @implementation
    public func placeSelf() -> WTF.String {
        self.propertyValueInternal(.PlaceSelf)
    }

    @cxx @implementation
    public func alignSelf() -> WTF.String {
        self.propertyValueInternal(.AlignSelf)
    }

    @cxx @implementation
    public func justifySelf() -> WTF.String {
        self.propertyValueInternal(.JustifySelf)
    }

    @cxx @implementation
    public func positionAnchor() -> WTF.String {
        self.propertyValueInternal(.PositionAnchor)
    }

    @cxx @implementation
    public func positionArea() -> WTF.String {
        self.propertyValueInternal(.PositionArea)
    }
}

// MARK: - CSSPageDescriptors Direct Getters

extension WebCore.CSSPageDescriptors {
    @cxx @implementation
    public func margin() -> WTF.String {
        self.propertyValueInternal(.Margin)
    }

    @cxx @implementation
    public func marginTop() -> WTF.String {
        self.propertyValueInternal(.MarginTop)
    }

    @cxx @implementation
    public func marginRight() -> WTF.String {
        self.propertyValueInternal(.MarginRight)
    }

    @cxx @implementation
    public func marginBottom() -> WTF.String {
        self.propertyValueInternal(.MarginBottom)
    }

    @cxx @implementation
    public func marginLeft() -> WTF.String {
        self.propertyValueInternal(.MarginLeft)
    }

    @cxx @implementation
    public func size() -> WTF.String {
        self.propertyValueInternal(.PageSize)
    }

    @cxx @implementation
    public func pageOrientation() -> WTF.String {
        self.propertyValueInternal(.PageOrientation)
    }
}
