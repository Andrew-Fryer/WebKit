// Copyright (C) 2019-2026 Apple Inc. All rights reserved.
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
// BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY,
// OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
// SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
// INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
// CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
// ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF
// THE POSSIBILITY OF SUCH DAMAGE.

internal import WebCore_Private.Core.CSSOMVariableReferenceValue
internal import WebCore_Private.Core.CSSTypedOMSwiftBridge
internal import WebCore_Private.Core.CSSUnparsedValue
internal import wtf

// Swift operators import every visible C++ operator of the same name; these modules define reference types that some of
// them name.
#if canImport(JavaScriptCore_Private)
internal import JavaScriptCore_Private.Cxx.DOMJITCallDOMGetterSnippet
internal import JavaScriptCore_Private.Cxx.Snippet
internal import JavaScriptCore_Private.Cxx.WasmCalleeGroup
internal import JavaScriptCore_Private.Cxx.WasmInstanceAnchor
internal import JavaScriptCore_Private.Cxx.WasmModule
internal import JavaScriptCore_Private.Cxx.WasmModuleDebugInfo
#endif

// MARK: - CSSOMVariableReferenceValue & CSSUnparsedValue Serialization

extension WebCore.CSSOMVariableReferenceValue {
    @cxx
    @implementation
    func toString() -> WTF.String {
        var buffer = CodeUnitBuffer()
        appendSerialized(into: &buffer)
        return buffer.makeWTFString()
    }

    fileprivate func appendSerialized(into buffer: inout CodeUnitBuffer) {
        buffer.appendASCII(0x76, 0x61, 0x72, 0x28)
        buffer.appendWTFString(self.m_variable)
        if let fallback = self.fallback() {
            buffer.appendASCII(0x2C)
            appendUnparsed(fallback, into: &buffer)
        }
        buffer.appendASCII(0x29)
    }
}

extension WebCore.CSSUnparsedValue {
    @cxx
    @implementation
    func serializeSwift() -> WTF.String {
        var buffer = CodeUnitBuffer()
        appendUnparsed(self, into: &buffer)
        return buffer.makeWTFString()
    }
}

// MARK: - Tokenization & Serialization Helpers

private func appendUnparsed(
    _ value: WebCore.CSSUnparsedValue,
    into buffer: inout CodeUnitBuffer
) {
    let count = value.length()
    for index in 0..<count {
        var text = WTF.String()
        if let varRef = WebCore.cssTypedOMUnparsedSegmentAt(value, index, &text) {
            varRef.appendSerialized(into: &buffer)
        } else {
            buffer.appendWTFString(text)
        }
    }
}

// MARK: - Token Stream Parsing

private enum UnparsedTokenKind: UInt8 {
    case other = 0
    case whitespace = 1
    case varFunction = 2
    case openBlock = 3
    case closeParen = 4
    case comma = 5
    case customIdent = 6
}

@inline(always)
private func tokenKind<T: FixedWidthInteger>(of entry: T) -> UnparsedTokenKind {
    UnparsedTokenKind(rawValue: UInt8(truncatingIfNeeded: entry >> 32)) ?? .other
}

@inline(never)
private func appendUnparsedSlice16(
    _ packedText: borrowing WTF.String,
    from start: Int,
    count len: Int,
    into buffer: inout CodeUnitBuffer
) {
    if len <= 0 {
        return
    }
    let span: Span<UInt16> = packedText.checkedSpan16()
    for offset in 0..<len {
        buffer.appendCodeUnit(span[start + offset])
    }
}

@inline(always)
private func appendUnparsedSlice(
    _ packedText: borrowing WTF.String,
    is8Bit: Bool,
    from start: Int,
    count len: Int,
    into buffer: inout CodeUnitBuffer
) {
    if is8Bit {
        buffer.appendWTFStringSlice(packedText, from: start, count: len)
    } else {
        appendUnparsedSlice16(packedText, from: start, count: len, into: &buffer)
    }
}

@inline(never)
private func makeLatin1SubstringFrom16Bit(
    _ packedText: borrowing WTF.String,
    from start: Int,
    count len: Int
) -> WTF.String {
    var nameBuffer = CodeUnitBuffer()
    nameBuffer.reserveCapacity(len)
    let span: Span<UInt16> = packedText.checkedSpan16()
    for offset in 0..<len {
        nameBuffer.appendCodeUnit(span[start + offset])
    }
    return nameBuffer.makeWTFString()
}

@_expose(Cxx)
func cssTypedOMUnparsedCreateFromTokens(
    _ packedText: consuming WTF.String,
    _ meta: consuming WebCore.CSSTypedOMUInt64List
) -> WebCore.CSSTypedOMStyleValueRef {
    let total = meta.items.size()
    let packedIs8Bit = packedText.is8Bit()
    var buffer = CodeUnitBuffer()
    var current = WebCore.cssTypedOMUnparsedPush(nil, WTF.String(), nil, false).get()
    var parentStack: [WebCore.CSSUnparsedValue] = []
    var identifiers: [WTF.String?] = []
    var index = 0

    while index < total {
        let entryIdx = index
        let entry = meta.at(entryIdx)
        index += 1
        let kind = tokenKind(of: entry)
        let start = entryIdx == 0 ? 0 : Int(meta.at(entryIdx - 1) & 0xFFFF_FFFF)
        let len = Int(entry & 0xFFFF_FFFF) - start
        if kind == .customIdent && index < total {
            index += 1
        }

        if kind == .varFunction {
            var arg = index
            while arg < total {
                if tokenKind(of: meta.at(arg)) != .whitespace { break }
                arg += 1
            }
            let nameIdx = arg
            var matched = false
            var nextKind: UnparsedTokenKind = .other
            var endArg = arg
            if nameIdx < total && tokenKind(of: meta.at(nameIdx)) == .customIdent {
                arg = (nameIdx + 1 < total) ? nameIdx + 2 : nameIdx + 1
                while arg < total {
                    if tokenKind(of: meta.at(arg)) != .whitespace { break }
                    arg += 1
                }
                if arg < total {
                    nextKind = tokenKind(of: meta.at(arg))
                    if nextKind == .comma || nextKind == .closeParen {
                        matched = true
                        endArg = arg
                    }
                }
            }
            if !matched {
                appendUnparsedSlice(packedText, is8Bit: packedIs8Bit, from: start, count: len, into: &buffer)
                if identifiers.isEmpty {
                    identifiers.reserveCapacity(4)
                }
                identifiers.append(nil)
                continue
            }

            if !buffer.isEmpty {
                _ = WebCore.cssTypedOMUnparsedPush(current, buffer.takeWTFString(), nil, false)
            }
            let rawMeta = meta.at(nameIdx + 1)
            let rawStart = Int(meta.at(nameIdx) & 0xFFFF_FFFF)
            let rawEnd = Int(rawMeta & 0xFFFF_FFFF)
            let rawName: WTF.String
            if !packedIs8Bit && (rawMeta >> 32) != 0 {
                rawName = makeLatin1SubstringFrom16Bit(packedText, from: rawStart, count: rawEnd - rawStart)
            } else {
                rawName = packedText.substring(UInt32(rawStart), UInt32(rawEnd - rawStart))
            }
            index = endArg + 1
            if nextKind == .comma {
                if identifiers.isEmpty {
                    identifiers.reserveCapacity(4)
                }
                identifiers.append(rawName)
                if parentStack.isEmpty {
                    parentStack.reserveCapacity(4)
                }
                parentStack.append(current)
                current = WebCore.cssTypedOMUnparsedPush(nil, WTF.String(), nil, false).get()
            } else {
                _ = WebCore.cssTypedOMUnparsedPush(current, rawName, nil, true)
            }
        } else if kind == .openBlock {
            appendUnparsedSlice(packedText, is8Bit: packedIs8Bit, from: start, count: len, into: &buffer)
            if identifiers.isEmpty {
                identifiers.reserveCapacity(4)
            }
            identifiers.append(nil)
        } else if kind == .closeParen {
            if !buffer.isEmpty {
                _ = WebCore.cssTypedOMUnparsedPush(current, buffer.takeWTFString(), nil, false)
            }
            if let popped = identifiers.popLast(), let topIdentifier = popped {
                let fallback = current
                current = parentStack.removeLast()
                _ = WebCore.cssTypedOMUnparsedPush(current, topIdentifier, fallback, true)
            } else {
                appendUnparsedSlice(packedText, is8Bit: packedIs8Bit, from: start, count: len, into: &buffer)
            }
        } else {
            appendUnparsedSlice(packedText, is8Bit: packedIs8Bit, from: start, count: len, into: &buffer)
        }
    }

    if !buffer.isEmpty {
        _ = WebCore.cssTypedOMUnparsedPush(current, buffer.takeWTFString(), nil, false)
    }
    return WebCore.CSSTypedOMStyleValueRef(current)
}
