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

// Copyright (C) 2004-2017 Apple Inc. All rights reserved.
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
// EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO,
// THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR
// PURPOSE ARE DISCLAIMED.  IN NO EVENT SHALL APPLE INC. OR
// CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL,
// EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO,
// PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR
// PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY
// OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
// (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
// OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.

internal import WebCore_Private

// Constant ASCII byte literals avoid swift_once initialization and per-call String.UTF8View._underlyingSpan() overhead.
private enum TextDumpLiterals {
    // "none "
    static let borderNone: [UInt8] = [0x6E, 0x6F, 0x6E, 0x65, 0x20]
    // "hidden "
    static let borderHidden: [UInt8] = [0x68, 0x69, 0x64, 0x64, 0x65, 0x6E, 0x20]
    // "inset "
    static let borderInset: [UInt8] = [0x69, 0x6E, 0x73, 0x65, 0x74, 0x20]
    // "groove "
    static let borderGroove: [UInt8] = [0x67, 0x72, 0x6F, 0x6F, 0x76, 0x65, 0x20]
    // "ridge "
    static let borderRidge: [UInt8] = [0x72, 0x69, 0x64, 0x67, 0x65, 0x20]
    // "outset "
    static let borderOutset: [UInt8] = [0x6F, 0x75, 0x74, 0x73, 0x65, 0x74, 0x20]
    // "dotted "
    static let borderDotted: [UInt8] = [0x64, 0x6F, 0x74, 0x74, 0x65, 0x64, 0x20]
    // "dashed "
    static let borderDashed: [UInt8] = [0x64, 0x61, 0x73, 0x68, 0x65, 0x64, 0x20]
    // "solid "
    static let borderSolid: [UInt8] = [0x73, 0x6F, 0x6C, 0x69, 0x64, 0x20]
    // "double "
    static let borderDouble: [UInt8] = [0x64, 0x6F, 0x75, 0x62, 0x6C, 0x65, 0x20]
    // "COMMENT"
    static let comment: [UInt8] = [0x43, 0x4F, 0x4D, 0x4D, 0x45, 0x4E, 0x54]
    // " (needs layout:"
    static let needsLayoutPrefix: [UInt8] = [0x20, 0x28, 0x6E, 0x65, 0x65, 0x64, 0x73, 0x20, 0x6C, 0x61, 0x79, 0x6F, 0x75, 0x74, 0x3A]
    // " self"
    static let layoutSelf: [UInt8] = [0x20, 0x73, 0x65, 0x6C, 0x66]
    // " positioned movement"
    static let layoutPositionedMovement: [UInt8] = [
        0x20, 0x70, 0x6F, 0x73, 0x69, 0x74, 0x69, 0x6F, 0x6E, 0x65, 0x64, 0x20, 0x6D, 0x6F, 0x76, 0x65, 0x6D, 0x65, 0x6E, 0x74,
    ]
    // " child"
    static let layoutChild: [UInt8] = [0x20, 0x63, 0x68, 0x69, 0x6C, 0x64]
    // " positioned child"
    static let layoutPositionedChild: [UInt8] = [
        0x20, 0x70, 0x6F, 0x73, 0x69, 0x74, 0x69, 0x6F, 0x6E, 0x65, 0x64, 0x20, 0x63, 0x68, 0x69, 0x6C, 0x64,
    ]
    // " (layout overflow "
    static let layoutOverflowPrefix: [UInt8] = [
        0x20, 0x28, 0x6C, 0x61, 0x79, 0x6F, 0x75, 0x74, 0x20, 0x6F, 0x76, 0x65, 0x72, 0x66, 0x6C, 0x6F, 0x77, 0x20,
    ]
    // " (visual overflow "
    static let visualOverflowPrefix: [UInt8] = [
        0x20, 0x28, 0x76, 0x69, 0x73, 0x75, 0x61, 0x6C, 0x20, 0x6F, 0x76, 0x65, 0x72, 0x66, 0x6C, 0x6F, 0x77, 0x20,
    ]
    // " none"
    static let borderWidthNone: [UInt8] = [0x20, 0x6E, 0x6F, 0x6E, 0x65]
    // " ("
    static let spaceOpenParen: [UInt8] = [0x20, 0x28]
    // "px "
    static let pxSpace: [UInt8] = [0x70, 0x78, 0x20]
    // " zI: "
    static let zIndexPrefix: [UInt8] = [0x20, 0x7A, 0x49, 0x3A, 0x20]
    // " {"
    static let spaceOpenBrace: [UInt8] = [0x20, 0x7B]
    // "} "
    static let closeBraceSpace: [UInt8] = [0x7D, 0x20]
    // "} *empty or unstyled AppleStyleSpan* "
    static let closeBraceEmptyAppleStyleSpanSpace: [UInt8] = [
        0x7D, 0x20, 0x2A, 0x65, 0x6D, 0x70, 0x74, 0x79, 0x20, 0x6F, 0x72, 0x20, 0x75, 0x6E, 0x73, 0x74, 0x79, 0x6C, 0x65, 0x64, 0x20, 0x41,
        0x70, 0x70, 0x6C, 0x65, 0x53, 0x74, 0x79, 0x6C, 0x65, 0x53, 0x70, 0x61, 0x6E, 0x2A, 0x20,
    ]
    // " [border:"
    static let borderPrefix: [UInt8] = [0x20, 0x5B, 0x62, 0x6F, 0x72, 0x64, 0x65, 0x72, 0x3A]
    // " ["
    static let spaceOpenBracket: [UInt8] = [0x20, 0x5B]
    // "intrinsic "
    static let intrinsicSpace: [UInt8] = [0x69, 0x6E, 0x74, 0x72, 0x69, 0x6E, 0x73, 0x69, 0x63, 0x20]
    // "+ CSS "
    static let plusCSSSpace: [UInt8] = [0x2B, 0x20, 0x43, 0x53, 0x53, 0x20]
    // "padding: "
    static let paddingPrefix: [UInt8] = [0x70, 0x61, 0x64, 0x64, 0x69, 0x6E, 0x67, 0x3A, 0x20]
    // "layer "
    static let layerPrefix: [UInt8] = [0x6C, 0x61, 0x79, 0x65, 0x72, 0x20]
    // " backgroundClip "
    static let backgroundClipPrefix: [UInt8] = [
        0x20, 0x62, 0x61, 0x63, 0x6B, 0x67, 0x72, 0x6F, 0x75, 0x6E, 0x64, 0x43, 0x6C, 0x69, 0x70, 0x20,
    ]
    // " clip "
    static let clipPrefix: [UInt8] = [0x20, 0x63, 0x6C, 0x69, 0x70, 0x20]
    // " scrollX "
    static let scrollXPrefix: [UInt8] = [0x20, 0x73, 0x63, 0x72, 0x6F, 0x6C, 0x6C, 0x58, 0x20]
    // " scrollY "
    static let scrollYPrefix: [UInt8] = [0x20, 0x73, 0x63, 0x72, 0x6F, 0x6C, 0x6C, 0x59, 0x20]
    // " scrollWidth "
    static let scrollWidthPrefix: [UInt8] = [0x20, 0x73, 0x63, 0x72, 0x6F, 0x6C, 0x6C, 0x57, 0x69, 0x64, 0x74, 0x68, 0x20]
    // " scrollHeight "
    static let scrollHeightPrefix: [UInt8] = [0x20, 0x73, 0x63, 0x72, 0x6F, 0x6C, 0x6C, 0x48, 0x65, 0x69, 0x67, 0x68, 0x74, 0x20]
    // " scrollbarHasRTLLayoutDirection"
    static let scrollbarRTL: [UInt8] = [
        0x20, 0x73, 0x63, 0x72, 0x6F, 0x6C, 0x6C, 0x62, 0x61, 0x72, 0x48, 0x61, 0x73, 0x52, 0x54, 0x4C, 0x4C, 0x61, 0x79, 0x6F, 0x75, 0x74,
        0x44, 0x69, 0x72, 0x65, 0x63, 0x74, 0x69, 0x6F, 0x6E,
    ]
    // " layerType: background only"
    static let layerTypeBackground: [UInt8] = [
        0x20, 0x6C, 0x61, 0x79, 0x65, 0x72, 0x54, 0x79, 0x70, 0x65, 0x3A, 0x20, 0x62, 0x61, 0x63, 0x6B, 0x67, 0x72, 0x6F, 0x75, 0x6E, 0x64,
        0x20, 0x6F, 0x6E, 0x6C, 0x79,
    ]
    // " layerType: foreground only"
    static let layerTypeForeground: [UInt8] = [
        0x20, 0x6C, 0x61, 0x79, 0x65, 0x72, 0x54, 0x79, 0x70, 0x65, 0x3A, 0x20, 0x66, 0x6F, 0x72, 0x65, 0x67, 0x72, 0x6F, 0x75, 0x6E, 0x64,
        0x20, 0x6F, 0x6E, 0x6C, 0x79,
    ]
    // " (composited "
    static let compositedPrefix: [UInt8] = [0x20, 0x28, 0x63, 0x6F, 0x6D, 0x70, 0x6F, 0x73, 0x69, 0x74, 0x65, 0x64, 0x20]
    // ", bounds="
    static let boundsPrefix: [UInt8] = [0x2C, 0x20, 0x62, 0x6F, 0x75, 0x6E, 0x64, 0x73, 0x3D]
    // ", drawsContent="
    static let drawsContentPrefix: [UInt8] = [0x2C, 0x20, 0x64, 0x72, 0x61, 0x77, 0x73, 0x43, 0x6F, 0x6E, 0x74, 0x65, 0x6E, 0x74, 0x3D]
    // ", paints into ancestor="
    static let paintsIntoAncestorPrefix: [UInt8] = [
        0x2C, 0x20, 0x70, 0x61, 0x69, 0x6E, 0x74, 0x73, 0x20, 0x69, 0x6E, 0x74, 0x6F, 0x20, 0x61, 0x6E, 0x63, 0x65, 0x73, 0x74, 0x6F, 0x72,
        0x3D,
    ]
    // " (shared backing of "
    static let sharedBackingPrefix: [UInt8] = [
        0x20, 0x28, 0x73, 0x68, 0x61, 0x72, 0x65, 0x64, 0x20, 0x62, 0x61, 0x63, 0x6B, 0x69, 0x6E, 0x67, 0x20, 0x6F, 0x66, 0x20,
    ]
    // "0x0"
    static let nullAddress: [UInt8] = [0x30, 0x78, 0x30]
    // " isolatesBlending"
    static let isolatesBlending: [UInt8] = [
        0x20, 0x69, 0x73, 0x6F, 0x6C, 0x61, 0x74, 0x65, 0x73, 0x42, 0x6C, 0x65, 0x6E, 0x64, 0x69, 0x6E, 0x67,
    ]
    // " blendMode: "
    static let blendModePrefix: [UInt8] = [0x20, 0x62, 0x6C, 0x65, 0x6E, 0x64, 0x4D, 0x6F, 0x64, 0x65, 0x3A, 0x20]
    // " negative z-order list ("
    static let negativeZOrderPrefix: [UInt8] = [
        0x20, 0x6E, 0x65, 0x67, 0x61, 0x74, 0x69, 0x76, 0x65, 0x20, 0x7A, 0x2D, 0x6F, 0x72, 0x64, 0x65, 0x72, 0x20, 0x6C, 0x69, 0x73, 0x74,
        0x20, 0x28,
    ]
    // " normal flow list ("
    static let normalFlowPrefix: [UInt8] = [
        0x20, 0x6E, 0x6F, 0x72, 0x6D, 0x61, 0x6C, 0x20, 0x66, 0x6C, 0x6F, 0x77, 0x20, 0x6C, 0x69, 0x73, 0x74, 0x20, 0x28,
    ]
    // " positive z-order list ("
    static let positiveZOrderPrefix: [UInt8] = [
        0x20, 0x70, 0x6F, 0x73, 0x69, 0x74, 0x69, 0x76, 0x65, 0x20, 0x7A, 0x2D, 0x6F, 0x72, 0x64, 0x65, 0x72, 0x20, 0x6C, 0x69, 0x73, 0x74,
        0x20, 0x28,
    ]
    // ")\n"
    static let closeParenNewline: [UInt8] = [0x29, 0x0A]
    // " fragment "
    static let fragmentPrefix: [UInt8] = [0x20, 0x66, 0x72, 0x61, 0x67, 0x6D, 0x65, 0x6E, 0x74, 0x20]
    // ": bounds in layer "
    static let boundsInLayerPrefix: [UInt8] = [
        0x3A, 0x20, 0x62, 0x6F, 0x75, 0x6E, 0x64, 0x73, 0x20, 0x69, 0x6E, 0x20, 0x6C, 0x61, 0x79, 0x65, 0x72, 0x20,
    ]
    // " fragment bounds "
    static let fragmentBoundsPrefix: [UInt8] = [
        0x20, 0x66, 0x72, 0x61, 0x67, 0x6D, 0x65, 0x6E, 0x74, 0x20, 0x62, 0x6F, 0x75, 0x6E, 0x64, 0x73, 0x20,
    ]
    // "nullopt"
    static let nullopt: [UInt8] = [0x6E, 0x75, 0x6C, 0x6C, 0x6F, 0x70, 0x74]
    // " of "
    static let ofSeparator: [UInt8] = [0x20, 0x6F, 0x66, 0x20]
    // "body"
    static let body: [UInt8] = [0x62, 0x6F, 0x64, 0x79]
    // "child "
    static let childPrefix: [UInt8] = [0x63, 0x68, 0x69, 0x6C, 0x64, 0x20]
    // "document"
    static let document: [UInt8] = [0x64, 0x6F, 0x63, 0x75, 0x6D, 0x65, 0x6E, 0x74]
    // "caret: position "
    static let caretPrefix: [UInt8] = [0x63, 0x61, 0x72, 0x65, 0x74, 0x3A, 0x20, 0x70, 0x6F, 0x73, 0x69, 0x74, 0x69, 0x6F, 0x6E, 0x20]
    // " (upstream affinity)"
    static let upstreamAffinity: [UInt8] = [
        0x20, 0x28, 0x75, 0x70, 0x73, 0x74, 0x72, 0x65, 0x61, 0x6D, 0x20, 0x61, 0x66, 0x66, 0x69, 0x6E, 0x69, 0x74, 0x79, 0x29,
    ]
    // "selection start: position "
    static let selectionStartPrefix: [UInt8] = [
        0x73, 0x65, 0x6C, 0x65, 0x63, 0x74, 0x69, 0x6F, 0x6E, 0x20, 0x73, 0x74, 0x61, 0x72, 0x74, 0x3A, 0x20, 0x70, 0x6F, 0x73, 0x69, 0x74,
        0x69, 0x6F, 0x6E, 0x20,
    ]
    // "\nselection end:   position "
    static let selectionEndPrefix: [UInt8] = [
        0x0A, 0x73, 0x65, 0x6C, 0x65, 0x63, 0x74, 0x69, 0x6F, 0x6E, 0x20, 0x65, 0x6E, 0x64, 0x3A, 0x20, 0x20, 0x20, 0x70, 0x6F, 0x73, 0x69,
        0x74, 0x69, 0x6F, 0x6E, 0x20,
    ]
    // "\"\""
    static let emptyQuoted: [UInt8] = [0x22, 0x22]
    // " "
    static let space: [UInt8] = [0x20]
    // ","
    static let comma: [UInt8] = [0x2C]
    // "x"
    static let xChar: [UInt8] = [0x78]
    // ")"
    static let closeParen: [UInt8] = [0x29]
    // "{"
    static let openBrace: [UInt8] = [0x7B]
    // "}"
    static let closeBrace: [UInt8] = [0x7D]
    // "]"
    static let closeBracket: [UInt8] = [0x5D]
    // "\n"
    static let newline: [UInt8] = [0x0A]
}

private enum LayerPaintPhase {
    case all
    case background
    case foreground
}

private enum DumpRect {
    case layout(WebCore.LayoutRect)
    case int(WebCore.IntRect)

    var isEmpty: Bool {
        switch self {
        case .layout(let rect):
            rect.isEmpty()
        case .int(let rect):
            rect.isEmpty()
        }
    }

    func contains(_ other: DumpRect) -> Bool {
        switch (self, other) {
        case (.layout(let lhs), .layout(let rhs)):
            lhs.contains(rhs)
        case (.int(let lhs), .int(let rhs)):
            lhs.contains(rhs)
        default:
            false
        }
    }

    func write(to ts: WebCore.TextStreamView) {
        switch self {
        case .layout(let rect):
            ts.writeLayoutRect(rect)
        case .int(let rect):
            ts.writeIntRect(rect)
        }
    }
}

private func printBorderStyle(_ ts: WebCore.TextStreamView, _ borderStyle: WebCore.BorderStyle) {
    switch borderStyle {
    case .None:
        ts.appendUTF8(TextDumpLiterals.borderNone.span)
    case .Hidden:
        ts.appendUTF8(TextDumpLiterals.borderHidden.span)
    case .Inset:
        ts.appendUTF8(TextDumpLiterals.borderInset.span)
    case .Groove:
        ts.appendUTF8(TextDumpLiterals.borderGroove.span)
    case .Ridge:
        ts.appendUTF8(TextDumpLiterals.borderRidge.span)
    case .Outset:
        ts.appendUTF8(TextDumpLiterals.borderOutset.span)
    case .Dotted:
        ts.appendUTF8(TextDumpLiterals.borderDotted.span)
    case .Dashed:
        ts.appendUTF8(TextDumpLiterals.borderDashed.span)
    case .Solid:
        ts.appendUTF8(TextDumpLiterals.borderSolid.span)
    case .Double:
        ts.appendUTF8(TextDumpLiterals.borderDouble.span)
    @unknown default:
        ts.appendUTF8(TextDumpLiterals.space.span)
    }
}

private func tagName(for node: WebCore.Node) -> WTF.String {
    if node.isDocumentNode() {
        return WTF.String()
    }
    if node.nodeType() == .Comment {
        return WTF.String(WTF.latin1CharactersOfBytes(TextDumpLiterals.comment.span))
    }
    return node.nodeName()
}

@inline(never)
private func appendEscapedCodeUnit(_ c: UInt16, to result: inout [UInt8]) {
    if c == 0x5C {
        result.append(0x5C)
        result.append(0x5C)
    } else if c == 0x22 {
        result.append(0x5C)
        result.append(0x22)
    } else if c == 0x0A || c == 0x00A0 {
        result.append(0x20)
    } else if c >= 0x20 && c < 0x7F {
        result.append(UInt8(c))
    } else {
        result.append(0x5C)
        result.append(0x78)
        result.append(0x7B)
        let hexString = Swift.String(c, radix: 16, uppercase: true)
        result.append(contentsOf: hexString.utf8)
        result.append(0x7D)
    }
}

private func quoteAndEscapeNonPrintablesBody(_ s: WTF.String) -> WTF.String {
    if s.isEmpty() {
        return WTF.String(WTF.latin1CharactersOfBytes(TextDumpLiterals.emptyQuoted.span))
    }
    if s.is8Bit() {
        let bytes: Span<UInt8> = WTF.bytesOfLatin1Characters(s.span8())
        var isCleanASCII = true
        for i in bytes.indices {
            let byte = bytes[i]
            if byte < 0x20 || byte >= 0x7F || byte == 0x5C || byte == 0x22 {
                isCleanASCII = false
                break
            }
        }
        if isCleanASCII {
            var result = [UInt8](repeating: 0x22, count: bytes.count + 2)
            for i in bytes.indices {
                result[i + 1] = bytes[i]
            }
            return WTF.String(WTF.latin1CharactersOfBytes(result.span))
        }
        var result: [UInt8] = []
        result.reserveCapacity(bytes.count + 8)
        result.append(0x22)
        for i in bytes.indices {
            let byte = bytes[i]
            if byte >= 0x20 && byte < 0x7F && byte != 0x5C && byte != 0x22 {
                result.append(byte)
            } else {
                appendEscapedCodeUnit(UInt16(byte), to: &result)
            }
        }
        result.append(0x22)
        return WTF.String(WTF.latin1CharactersOfBytes(result.span))
    }
    var result: [UInt8] = []
    result.reserveCapacity(Int(s.length()) + 8)
    result.append(0x22)
    let codeUnits: Span<UInt16> = s.checkedSpan16()
    for i in codeUnits.indices {
        let c = codeUnits[i]
        if c >= 0x20 && c < 0x7F && c != 0x5C && c != 0x22 {
            result.append(UInt8(c))
        } else {
            appendEscapedCodeUnit(c, to: &result)
        }
    }
    result.append(0x22)
    return WTF.String(WTF.latin1CharactersOfBytes(result.span))
}

private func shouldEnableSubpixelPrecisionBody(_ document: WebCore.Document) -> Bool {
    // If LBSE is activated and the document contains outermost <svg> elements, generate the text
    // representation with subpixel precision. It would be awkward to only see the SVG part of a
    // compound document with subpixel precision in the render tree dumps, and not the surrounding content.
    document.settings().layerBasedSVGEngineEnabled() && document.mayHaveRenderedSVGRootElements()
}

private func maxLayoutOverflow(_ box: WebCore.RenderBox) -> WebCore.LayoutSize {
    let overflowRect = box.layoutOverflowRect()
    return WebCore.LayoutSize(overflowRect.maxX(), overflowRect.maxY())
}

private func writeDebugInfoBody(
    _ ts: WebCore.TextStreamView,
    _ object: WebCore.RenderObject,
    _ behavior: WebCore.RenderAsTextFlags
) {
    if behavior.contains(.ShowIDAndClass) {
        if let node = object.node() {
            WebCore.RenderTreeAsText.writeElementIDAndClass(ts, node)
        }
    }

    if behavior.contains(.ShowLayoutState) {
        let needsLayout =
            object.selfNeedsLayout()
            || object.needsOutOfFlowMovementLayout()
            || object.outOfFlowChildNeedsLayout()
            || object.normalChildNeedsLayout()
        if needsLayout {
            ts.appendUTF8(TextDumpLiterals.needsLayoutPrefix.span)
        }

        var havePrevious = false
        if object.selfNeedsLayout() {
            ts.appendUTF8(TextDumpLiterals.layoutSelf.span)
            havePrevious = true
        }

        if object.needsOutOfFlowMovementLayout() {
            if havePrevious {
                ts.appendUTF8(TextDumpLiterals.comma.span)
            }
            havePrevious = true
            ts.appendUTF8(TextDumpLiterals.layoutPositionedMovement.span)
        }

        if object.normalChildNeedsLayout() {
            if havePrevious {
                ts.appendUTF8(TextDumpLiterals.comma.span)
            }
            havePrevious = true
            ts.appendUTF8(TextDumpLiterals.layoutChild.span)
        }

        if object.outOfFlowChildNeedsLayout() {
            if havePrevious {
                ts.appendUTF8(TextDumpLiterals.comma.span)
            }
            ts.appendUTF8(TextDumpLiterals.layoutPositionedChild.span)
        }

        if needsLayout {
            ts.appendUTF8(TextDumpLiterals.closeParen.span)
        }
    }

    if behavior.contains(.ShowOverflow) {
        if let box = object.asRenderBox(), box.hasRenderOverflow() {
            let layoutOverflow = box.layoutOverflowRect()
            ts.appendUTF8(TextDumpLiterals.layoutOverflowPrefix.span)
            ts.writeInt(layoutOverflow.x().toInt())
            ts.appendUTF8(TextDumpLiterals.comma.span)
            ts.writeInt(layoutOverflow.y().toInt())
            ts.appendUTF8(TextDumpLiterals.space.span)
            ts.writeInt(layoutOverflow.width().toInt())
            ts.appendUTF8(TextDumpLiterals.xChar.span)
            ts.writeInt(layoutOverflow.height().toInt())
            ts.appendUTF8(TextDumpLiterals.closeParen.span)

            if box.hasVisualOverflow() {
                let visualOverflow = box.visualOverflowRect()
                ts.appendUTF8(TextDumpLiterals.visualOverflowPrefix.span)
                ts.writeInt(visualOverflow.x().toInt())
                ts.appendUTF8(TextDumpLiterals.comma.span)
                ts.writeInt(visualOverflow.y().toInt())
                ts.appendUTF8(TextDumpLiterals.space.span)
                ts.writeInt(visualOverflow.width().toInt())
                ts.appendUTF8(TextDumpLiterals.xChar.span)
                ts.writeInt(visualOverflow.height().toInt())
                ts.appendUTF8(TextDumpLiterals.closeParen.span)
            }
        }

        if let renderSVGModelObject = object.asRenderSVGModelObject(), renderSVGModelObject.hasVisualOverflow() {
            let visualOverflow = renderSVGModelObject.visualOverflowRectEquivalent()
            ts.appendUTF8(TextDumpLiterals.visualOverflowPrefix.span)
            ts.writeLayoutUnit(visualOverflow.x())
            ts.appendUTF8(TextDumpLiterals.comma.span)
            ts.writeLayoutUnit(visualOverflow.y())
            ts.appendUTF8(TextDumpLiterals.space.span)
            ts.writeLayoutUnit(visualOverflow.width())
            ts.appendUTF8(TextDumpLiterals.xChar.span)
            ts.writeLayoutUnit(visualOverflow.height())
            ts.appendUTF8(TextDumpLiterals.closeParen.span)
        }
    }
}

private func printBorder(
    _ ts: WebCore.TextStreamView,
    _ renderElement: WebCore.RenderElement,
    _ width: WebCore.LayoutUnit,
    _ side: UInt32
) {
    if width.rawValue() == 0 {
        ts.appendUTF8(TextDumpLiterals.borderWidthNone.span)
    } else {
        ts.appendUTF8(TextDumpLiterals.spaceOpenParen.span)
        ts.writeLayoutUnit(width)
        ts.appendUTF8(TextDumpLiterals.pxSpace.span)
        printBorderStyle(ts, WebCore.RenderTreeAsText.borderStyleForSide(renderElement, side))
        WebCore.RenderTreeAsText.writeBorderColorForSide(ts, renderElement, side)
        ts.appendUTF8(TextDumpLiterals.closeParen.span)
    }
}

private func writeRenderObjectBody(
    _ ts: WebCore.TextStreamView,
    _ o: WebCore.RenderObject,
    _ behavior: WebCore.RenderAsTextFlags
) {
    WebCore.RenderTreeAsText.writeRenderName(ts, o)

    if behavior.contains(.ShowAddresses) {
        ts.appendUTF8(TextDumpLiterals.space.span)
        ts.writeRendererAddress(o)
    }

    // Text dumps the z-index of its parent.
    // FIXME: This should log even when value->value is zero.
    if let zIndex = WebCore.RenderTreeAsText.usedZIndexValue(o).value, zIndex != 0 {
        ts.appendUTF8(TextDumpLiterals.zIndexPrefix.span)
        ts.writeInt(zIndex)
    }

    var wroteCloseBraceSpace = false
    if let node = o.node(), !o.isPseudoElement(), !(o.parent()?.isPseudoElement() ?? false) {
        let nodeTagName = tagName(for: node)
        if !nodeTagName.isEmpty() {
            ts.appendUTF8(TextDumpLiterals.spaceOpenBrace.span)
            ts.writeString(nodeTagName)
            // flag empty or unstyled AppleStyleSpan because we never
            // want to leave them in the DOM
            if node.isElementNode(), WebCore.RenderTreeAsText.isEmptyOrUnstyledAppleStyleSpan(node) {
                ts.appendUTF8(TextDumpLiterals.closeBraceEmptyAppleStyleSpanSpace.span)
            } else {
                ts.appendUTF8(TextDumpLiterals.closeBraceSpace.span)
            }
            wroteCloseBraceSpace = true
        }
    }

    let enableSubpixelPrecisionForTextDump = shouldEnableSubpixelPrecisionBody(o.document())
    let isSVGModelObject = o.isRenderSVGModelObject()
    let r: WebCore.LayoutRect
    if o.isRenderTextOrLineBreak(), let textRect = WebCore.RenderTreeAsText.textOrLineBreakLinesBoundingBox(o).value {
        r = textRect
    } else if o.isInlineBox(), let boxModel = o.asRenderBoxModelObject() {
        r = boxModel.borderBoxRectInContainer()
    } else if o.isRenderTableCell(), let cellRect = WebCore.RenderTreeAsText.tableCellGeometryRect(o).value {
        r = cellRect
    } else if let box = o.asRenderBox() {
        r = box.borderBoxRectInContainer()
    } else if isSVGModelObject, let svgModelObject = o.asRenderSVGModelObject() {
        r = svgModelObject.frameRectEquivalent()
        assert(r.location() == svgModelObject.currentSVGLayoutLocation())
    } else {
        r = WebCore.LayoutRect()
    }
    // FIXME: Convert layout test results to report sub-pixel values, in the meantime using enclosingIntRect
    // for consistency with old results.
    if !wroteCloseBraceSpace {
        ts.appendUTF8(TextDumpLiterals.space.span)
    }
    if enableSubpixelPrecisionForTextDump {
        ts.writeLayoutRect(r)
    } else {
        ts.writeIntRect(WebCore.enclosingIntRect(r))
    }

    if isSVGModelObject, let svgModelObject = o.asRenderSVGModelObject() {
        WebCore.RenderTreeAsText.writeSVGModelObjectDetails(ts, svgModelObject, behavior)
        writeDebugInfoBody(ts, o, behavior)
        return
    }

    if let renderElement = o.asRenderElement() {
        if o.isRenderFileUploadControl(), let fileText = WebCore.RenderTreeAsText.fileUploadControlTextValue(renderElement).value {
            ts.appendUTF8(TextDumpLiterals.space.span)
            ts.writeString(quoteAndEscapeNonPrintablesBody(fileText))
        }

        if let parent = parentRendererOfRenderObject(renderElement) {
            WebCore.RenderTreeAsText.writeElementColorsForDump(ts, renderElement, parent)
        }

        guard let box = o.asRenderBoxModelObject(), !box.isRenderLineBreak() else {
            return
        }

        var borderTop = box.borderTop()
        var borderRight = box.borderRight()
        var borderBottom = box.borderBottom()
        var borderLeft = box.borderLeft()
        if box.isFieldset() {
            let intrinsicBorder = WebCore.RenderTreeAsText.fieldsetIntrinsicBorder(box)
            switch renderElement.writingMode().blockDirection() {
            case .TopToBottom:
                borderTop = borderTop - intrinsicBorder
            case .BottomToTop:
                borderBottom = borderBottom - intrinsicBorder
            case .LeftToRight:
                borderLeft = borderLeft - intrinsicBorder
            case .RightToLeft:
                borderRight = borderRight - intrinsicBorder
            @unknown default:
                break
            }
        }
        if borderTop.rawValue() != 0 || borderRight.rawValue() != 0 || borderBottom.rawValue() != 0 || borderLeft.rawValue() != 0 {
            let overridden = WebCore.RenderTreeAsText.borderImageOverridesWidths(renderElement)
            ts.appendUTF8(TextDumpLiterals.borderPrefix.span)

            printBorder(ts, renderElement, borderTop, 0)

            if WebCore.RenderTreeAsText.borderSideDiffersFromPrevious(renderElement, 1)
                || (overridden && borderRight.rawValue() != borderTop.rawValue())
            {
                printBorder(ts, renderElement, borderRight, 1)
            }

            if WebCore.RenderTreeAsText.borderSideDiffersFromPrevious(renderElement, 2)
                || (overridden && borderBottom.rawValue() != borderRight.rawValue())
            {
                printBorder(ts, renderElement, borderBottom, 2)
            }

            if WebCore.RenderTreeAsText.borderSideDiffersFromPrevious(renderElement, 3)
                || (overridden && borderLeft.rawValue() != borderBottom.rawValue())
            {
                printBorder(ts, renderElement, borderLeft, 3)
            }
            ts.appendUTF8(TextDumpLiterals.closeBracket.span)
        }

        // We want to show any layout padding, both CSS padding and intrinsic padding, so we can't just check o.style().hasPadding().
        if o.isRenderMathMLBlock()
            && (box.paddingTop().rawValue() != 0
                || box.paddingRight().rawValue() != 0
                || box.paddingBottom().rawValue() != 0
                || box.paddingLeft().rawValue() != 0)
        {
            ts.appendUTF8(TextDumpLiterals.spaceOpenBracket.span)
            let cssTop = box.computedCSSPaddingTop()
            let cssRight = box.computedCSSPaddingRight()
            let cssBottom = box.computedCSSPaddingBottom()
            let cssLeft = box.computedCSSPaddingLeft()
            if box.paddingTop().rawValue() != cssTop.rawValue()
                || box.paddingRight().rawValue() != cssRight.rawValue()
                || box.paddingBottom().rawValue() != cssBottom.rawValue()
                || box.paddingLeft().rawValue() != cssLeft.rawValue()
            {
                ts.appendUTF8(TextDumpLiterals.intrinsicSpace.span)
                if cssTop.rawValue() != 0 || cssRight.rawValue() != 0 || cssBottom.rawValue() != 0 || cssLeft.rawValue() != 0 {
                    ts.appendUTF8(TextDumpLiterals.plusCSSSpace.span)
                }
            }
            ts.appendUTF8(TextDumpLiterals.paddingPrefix.span)
            ts.writeInt(WebCore.roundToInt(box.paddingTop()))
            ts.appendUTF8(TextDumpLiterals.space.span)
            ts.writeInt(WebCore.roundToInt(box.paddingRight()))
            ts.appendUTF8(TextDumpLiterals.space.span)
            ts.writeInt(WebCore.roundToInt(box.paddingBottom()))
            ts.appendUTF8(TextDumpLiterals.space.span)
            ts.writeInt(WebCore.roundToInt(box.paddingLeft()))
            ts.appendUTF8(TextDumpLiterals.closeBracket.span)
        }
    }

    if o.isRenderTableCell() {
        WebCore.RenderTreeAsText.writeTableCellInfo(ts, o)
    }
    writeDebugInfoBody(ts, o, behavior)
}

private func writeRendererTreeBody(
    _ ts: WebCore.TextStreamView,
    _ renderer: WebCore.RenderObject,
    _ behavior: WebCore.RenderAsTextFlags
) {
    if (renderer.isSVGRenderer() || renderer.isRenderSVGGradientStop() || renderer.isRenderSVGInlineText())
        && WebCore.RenderTreeAsText.tryWriteLegacySVGRenderer(ts, renderer, behavior)
    {
        return
    }

    ts.writeIndent()
    writeRenderObjectBody(ts, renderer, behavior)
    ts.appendUTF8(TextDumpLiterals.newline.span)

    ts.increaseIndent(1)
    defer { ts.decreaseIndent(1) }

    if renderer.isRenderText() && WebCore.RenderTreeAsText.tryWriteTextRuns(ts, renderer) {
        return
    }

    if let element = renderer.asRenderElement() {
        var child = element.firstChild()
        while let current = child {
            if !current.hasLayer() {
                writeRendererTreeBody(ts, current, behavior)
            }
            child = current.nextSibling()
        }
    }

    if renderer.isRenderWidget() || renderer.isRenderSVGModelObject() || renderer.isRenderSVGRoot() {
        WebCore.RenderTreeAsText.writeWidgetAndSVGResources(ts, renderer, behavior)
    }
}

private func writeLayerUsingGeometryType(
    _ ts: WebCore.TextStreamView,
    _ layer: WebCore.RenderLayer,
    _ layerBounds: DumpRect,
    _ backgroundClipRect: DumpRect,
    _ clipRect: DumpRect,
    _ paintPhase: LayerPaintPhase,
    _ behavior: WebCore.RenderAsTextFlags
) {
    ts.writeIndent()
    ts.appendUTF8(TextDumpLiterals.layerPrefix.span)

    if behavior.contains(.ShowAddresses) {
        ts.writeLayerAddress(layer)
        ts.appendUTF8(TextDumpLiterals.space.span)
        WebCore.RenderTreeAsText.writeScrollableAreaAddress(ts, layer)
    }

    layerBounds.write(to: ts)

    if !layerBounds.isEmpty {
        if !backgroundClipRect.contains(layerBounds) {
            ts.appendUTF8(TextDumpLiterals.backgroundClipPrefix.span)
            backgroundClipRect.write(to: ts)
        }
        if !clipRect.contains(layerBounds) {
            ts.appendUTF8(TextDumpLiterals.clipPrefix.span)
            clipRect.write(to: ts)
        }
    }

    if layer.renderer().hasNonVisibleOverflow() {
        if let scrollableArea = layer.scrollableArea() {
            let renderBox = layer.renderBox()
            let scrollOffset = scrollableArea.scrollOffset()
            if scrollOffset.x() != 0 {
                ts.appendUTF8(TextDumpLiterals.scrollXPrefix.span)
                ts.writeInt(scrollOffset.x())
            }
            if scrollOffset.y() != 0 {
                ts.appendUTF8(TextDumpLiterals.scrollYPrefix.span)
                ts.writeInt(scrollOffset.y())
            }
            if let renderBox, WebCore.roundToInt(renderBox.paddingBoxWidth()) != scrollableArea.scrollWidth() {
                ts.appendUTF8(TextDumpLiterals.scrollWidthPrefix.span)
                ts.writeInt(scrollableArea.scrollWidth())
            }
            if let renderBox, WebCore.roundToInt(renderBox.paddingBoxHeight()) != scrollableArea.scrollHeight() {
                ts.appendUTF8(TextDumpLiterals.scrollHeightPrefix.span)
                ts.writeInt(scrollableArea.scrollHeight())
            }
        }
        if WebCore.RenderTreeAsText.hasRTLLayoutDirectionVerticalScrollbar(layer) {
            ts.appendUTF8(TextDumpLiterals.scrollbarRTL.span)
        }
    }

    switch paintPhase {
    case .background:
        ts.appendUTF8(TextDumpLiterals.layerTypeBackground.span)
    case .foreground:
        ts.appendUTF8(TextDumpLiterals.layerTypeForeground.span)
    case .all:
        break
    }

    if behavior.contains(.ShowCompositedLayers) {
        if layer.isComposited(), let backing = layer.backing() {
            ts.appendUTF8(TextDumpLiterals.compositedPrefix.span)
            WebCore.RenderTreeAsText.writeCompositingReasons(ts, layer)
            ts.appendUTF8(TextDumpLiterals.boundsPrefix.span)
            ts.writeLayoutRect(backing.compositedBounds())
            ts.appendUTF8(TextDumpLiterals.drawsContentPrefix.span)
            ts.writeBool(WebCore.RenderTreeAsText.backingDrawsContent(layer))
            ts.appendUTF8(TextDumpLiterals.paintsIntoAncestorPrefix.span)
            ts.writeBool(backing.paintsIntoCompositedAncestor())
            ts.appendUTF8(TextDumpLiterals.closeParen.span)
        } else if layer.paintsIntoProvidedBacking() {
            ts.appendUTF8(TextDumpLiterals.sharedBackingPrefix.span)
            if let provider = layer.backingProviderLayer() {
                ts.writeLayerAddress(provider)
            } else {
                ts.appendUTF8(TextDumpLiterals.nullAddress.span)
            }
            ts.appendUTF8(TextDumpLiterals.closeParen.span)
        }
    }

    if layer.isolatesBlending() {
        ts.appendUTF8(TextDumpLiterals.isolatesBlending.span)
    }
    if layer.hasBlendMode() {
        ts.appendUTF8(TextDumpLiterals.blendModePrefix.span)
        WebCore.RenderTreeAsText.writeCompositeOperatorName(ts, layer.blendMode())
    }

    ts.appendUTF8(TextDumpLiterals.newline.span)
}

private func writeLayer(
    _ ts: WebCore.TextStreamView,
    _ layer: WebCore.RenderLayer,
    _ layerBounds: WebCore.LayoutRect,
    _ backgroundClipRect: WebCore.LayoutRect,
    _ clipRect: WebCore.LayoutRect,
    _ paintPhase: LayerPaintPhase = .all,
    _ behavior: WebCore.RenderAsTextFlags = WebCore.RenderAsTextFlags()
) {
    if shouldEnableSubpixelPrecisionBody(layer.renderer().document()) {
        writeLayerUsingGeometryType(
            ts,
            layer,
            .layout(layerBounds),
            .layout(backgroundClipRect),
            .layout(clipRect),
            paintPhase,
            behavior
        )
        return
    }

    writeLayerUsingGeometryType(
        ts,
        layer,
        .int(WebCore.snappedIntRect(layerBounds)),
        .int(WebCore.snappedIntRect(backgroundClipRect)),
        .int(WebCore.snappedIntRect(clipRect)),
        paintPhase,
        behavior
    )
}

private func writeLayerRenderers(
    _ ts: WebCore.TextStreamView,
    _ layer: WebCore.RenderLayer,
    _ paintPhase: LayerPaintPhase,
    _ behavior: WebCore.RenderAsTextFlags
) {
    if paintPhase != .background {
        ts.increaseIndent(1)
        defer { ts.decreaseIndent(1) }
        writeRendererTreeBody(ts, layer.renderer(), behavior)
    }
}

private func writeLayersBody(
    _ ts: WebCore.TextStreamView,
    _ rootLayer: WebCore.RenderLayer,
    _ layer: WebCore.RenderLayer,
    _ paintRect: WebCore.LayoutRect,
    _ behavior: WebCore.RenderAsTextFlags
) {
    // FIXME: Apply overflow to the root layer to not break every test. Complete hack. Sigh.
    var paintDirtyRect = paintRect
    if isSameRenderLayer(rootLayer, layer), let renderBox = rootLayer.renderBox() {
        let overflowMaxX = renderBox.layoutOverflowRect().maxX()
        let overflowMaxY = renderBox.layoutOverflowRect().maxY()
        paintDirtyRect.setWidth(paintDirtyRect.width().rawValue() > overflowMaxX.rawValue() ? paintDirtyRect.width() : overflowMaxX)
        paintDirtyRect.setHeight(paintDirtyRect.height().rawValue() > overflowMaxY.rawValue() ? paintDirtyRect.height() : overflowMaxY)
        let currentLayerRect = layer.rect()
        let currentLayerSize = WebCore.IntSize(currentLayerRect.width().toInt(), currentLayerRect.height().toInt())
        let expandedSize = currentLayerSize.expandedTo(
            WebCore.snappedIntSize(maxLayoutOverflow(renderBox), WebCore.LayoutPoint())
        )
        layer.setSize(expandedSize)
        layer.setNeedsPositionUpdate()
    }

    // Calculate the clip rects we should use.
    let offsetFromRoot = layer.offsetFromAncestor(rootLayer)
    let clipRectsContext = RenderLayerClipRectsContext(
        rootLayer,
        WebCore.PaintingClipRects,
        WebCore.RenderLayer.clipRectTemporaryOptionsForSwift()
    )
    let rects = layer.calculateRects(clipRectsContext, offsetFromRoot, paintDirtyRect)

    // Ensure our lists are up-to-date.
    layer.updateLayerListsIfNeeded()
    layer.updateDescendantDependentFlags()

    // SVG layers with non-empty bounds bypass the intersectsDamageRect cull. layerBounds (via
    // offsetFromAncestor) accumulates raw location() without the SVG transforms of the ancestor
    // chain, so it sits in a different space than the damage rect and on-screen layers get wrongly
    // culled. Empty SVG layers keep the normal cull so they stay out of the dump.
    let isNonEmptySVGLayer = layer.renderer().isSVGLayerAwareRenderer() && !rects.layerBounds().isEmpty()
    let shouldPaint =
        behavior.contains(.ShowAllLayers)
        || isNonEmptySVGLayer
        || layer.intersectsDamageRect(
            rects.layerBounds(),
            rects.dirtyBackgroundRect().rectValue(),
            rootLayer,
            offsetFromRoot
        )
    let negativeZOrderCount = layer.paintOrderListCount(.Negative)
    let paintsBackgroundSeparately = negativeZOrderCount > 0
    if shouldPaint && paintsBackgroundSeparately {
        writeLayer(
            ts,
            layer,
            rects.layerBounds(),
            rects.dirtyBackgroundRect().rectValue(),
            rects.dirtyForegroundRect().rectValue(),
            .background,
            behavior
        )
        writeLayerRenderers(ts, layer, .background, behavior)
    }

    if negativeZOrderCount > 0 {
        if behavior.contains(.ShowLayerNesting) {
            ts.writeIndent()
            ts.appendUTF8(TextDumpLiterals.negativeZOrderPrefix.span)
            ts.writeUInt64(UInt64(negativeZOrderCount))
            ts.appendUTF8(TextDumpLiterals.closeParenNewline.span)
            ts.increaseIndent(1)
        }

        var index = 0
        while index < negativeZOrderCount {
            writeLayersBody(ts, rootLayer, layer.paintOrderListLayer(.Negative, index), paintDirtyRect, behavior)
            index += 1
        }

        if behavior.contains(.ShowLayerNesting) {
            ts.decreaseIndent(1)
        }
    }

    if shouldPaint {
        let phase: LayerPaintPhase = paintsBackgroundSeparately ? .foreground : .all
        writeLayer(
            ts,
            layer,
            rects.layerBounds(),
            rects.dirtyBackgroundRect().rectValue(),
            rects.dirtyForegroundRect().rectValue(),
            phase,
            behavior
        )

        if behavior.contains(.ShowLayerFragments) {
            var layerFragments = WebCore.LayerFragments()
            layer.collectFragments(
                into: &layerFragments,
                rootLayer,
                paintDirtyRect,
                WebCore.RenderLayer.ExcludeCompositedPaginatedLayers,
                WebCore.PaintingClipRects,
                WebCore.RenderLayer.clipRectTemporaryOptionsForSwift(),
                offsetFromRoot
            )

            let fragmentCount = layerFragments.size()
            if fragmentCount > 1 {
                ts.increaseIndent(2)
                defer { ts.decreaseIndent(2) }
                var i = 0
                while i < fragmentCount {
                    let fragment = layerFragments[i]
                    ts.writeIndent()
                    ts.appendUTF8(TextDumpLiterals.fragmentPrefix.span)
                    ts.writeUInt(UInt32(i))
                    ts.appendUTF8(TextDumpLiterals.boundsInLayerPrefix.span)
                    ts.writeLayoutRect(fragment.layerBounds())
                    ts.appendUTF8(TextDumpLiterals.fragmentBoundsPrefix.span)
                    if let boundingBox = fragment.boundingBox().value {
                        ts.writeLayoutRect(boundingBox)
                    } else {
                        ts.appendUTF8(TextDumpLiterals.nullopt.span)
                    }
                    ts.appendUTF8(TextDumpLiterals.newline.span)
                    i += 1
                }
            }
        }

        writeLayerRenderers(ts, layer, phase, behavior)
    }

    let normalFlowCount = layer.paintOrderListCount(.NormalFlow)
    if normalFlowCount > 0 {
        if behavior.contains(.ShowLayerNesting) {
            ts.writeIndent()
            ts.appendUTF8(TextDumpLiterals.normalFlowPrefix.span)
            ts.writeUInt64(UInt64(normalFlowCount))
            ts.appendUTF8(TextDumpLiterals.closeParenNewline.span)
            ts.increaseIndent(1)
        }

        var index = 0
        while index < normalFlowCount {
            writeLayersBody(ts, rootLayer, layer.paintOrderListLayer(.NormalFlow, index), paintDirtyRect, behavior)
            index += 1
        }

        if behavior.contains(.ShowLayerNesting) {
            ts.decreaseIndent(1)
        }
    }

    let positiveZOrderCount = layer.paintOrderListCount(.Positive)
    if positiveZOrderCount > 0 {
        if behavior.contains(.ShowLayerNesting) {
            ts.writeIndent()
            ts.appendUTF8(TextDumpLiterals.positiveZOrderPrefix.span)
            ts.writeUInt64(UInt64(positiveZOrderCount))
            ts.appendUTF8(TextDumpLiterals.closeParenNewline.span)
            ts.increaseIndent(1)
        }

        var index = 0
        while index < positiveZOrderCount {
            writeLayersBody(ts, rootLayer, layer.paintOrderListLayer(.Positive, index), paintDirtyRect, behavior)
            index += 1
        }

        if behavior.contains(.ShowLayerNesting) {
            ts.decreaseIndent(1)
        }
    }
}

private func writeNodePosition(_ ts: WebCore.TextStreamView, _ node: WebCore.Node) {
    let body = node.document().bodyOrFrameset()
    var current: WebCore.Node? = node
    var isFirst = true
    while let n = current {
        let parent = n.parentOrShadowHostNode()
        if !isFirst {
            ts.appendUTF8(TextDumpLiterals.ofSeparator.span)
        }
        isFirst = false
        if parent != nil {
            if let body, n.isSameNode(body) {
                // We don't care what offset body may be in the document.
                ts.appendUTF8(TextDumpLiterals.body.span)
                break
            }
            if n.isShadowRoot() {
                ts.appendUTF8(TextDumpLiterals.openBrace.span)
                ts.writeString(tagName(for: n))
                ts.appendUTF8(TextDumpLiterals.closeBrace.span)
            } else {
                ts.appendUTF8(TextDumpLiterals.childPrefix.span)
                ts.writeUInt(n.computeNodeIndex())
                ts.appendUTF8(TextDumpLiterals.spaceOpenBrace.span)
                ts.writeString(tagName(for: n))
                ts.appendUTF8(TextDumpLiterals.closeBrace.span)
            }
        } else {
            ts.appendUTF8(TextDumpLiterals.document.span)
        }
        current = parent
    }
}

private func writeSelection(_ ts: WebCore.TextStreamView, _ renderer: WebCore.RenderBox) {
    let info = WebCore.RenderTreeAsText.selectionInfo(renderer)
    if info.kind == 1 {
        ts.appendUTF8(TextDumpLiterals.caretPrefix.span)
        ts.writeInt(info.startOffset)
        ts.appendUTF8(TextDumpLiterals.ofSeparator.span)
        if let startNode = info.startNode() {
            writeNodePosition(ts, startNode)
        }
        if info.hasUpstreamAffinity {
            ts.appendUTF8(TextDumpLiterals.upstreamAffinity.span)
        }
        ts.appendUTF8(TextDumpLiterals.newline.span)
    } else if info.kind == 2 {
        ts.appendUTF8(TextDumpLiterals.selectionStartPrefix.span)
        ts.writeInt(info.startOffset)
        ts.appendUTF8(TextDumpLiterals.ofSeparator.span)
        if let startNode = info.startNode() {
            writeNodePosition(ts, startNode)
        }
        ts.appendUTF8(TextDumpLiterals.selectionEndPrefix.span)
        ts.writeInt(info.endOffset)
        ts.appendUTF8(TextDumpLiterals.ofSeparator.span)
        if let endNode = info.endNode() {
            writeNodePosition(ts, endNode)
        }
        ts.appendUTF8(TextDumpLiterals.newline.span)
    }
}

extension WebCore.RenderTreeAsText {
    /// Quotes a string and escapes backslashes, quotes, newlines, non-breaking spaces, and non-printable code units.
    @cxx
    @implementation
    public static func quoteAndEscapeNonPrintablesString(_ s: WTF.String) -> WTF.String {
        quoteAndEscapeNonPrintablesBody(s)
    }

    /// Writes a single render object's text dump into the text stream view.
    @cxx
    @implementation
    public static func writeRenderObjectView(
        _ ts: WebCore.TextStreamView,
        _ o: borrowing WebCore.RenderObject,
        _ behavior: WebCore.RenderAsTextFlags
    ) {
        writeRenderObjectBody(ts, o, behavior)
    }

    /// Writes optional ID, class, layout state, and overflow debug information for a render object.
    @cxx
    @implementation
    public static func writeDebugInfoView(
        _ ts: WebCore.TextStreamView,
        _ object: borrowing WebCore.RenderObject,
        _ behavior: WebCore.RenderAsTextFlags
    ) {
        writeDebugInfoBody(ts, object, behavior)
    }

    /// Writes a render object subtree into the text stream view.
    @cxx
    @implementation
    public static func writeView(
        _ ts: WebCore.TextStreamView,
        _ renderer: borrowing WebCore.RenderObject,
        _ behavior: WebCore.RenderAsTextFlags
    ) {
        writeRendererTreeBody(ts, renderer, behavior)
    }

    /// Writes the layer tree rooted at `layer` relative to `rootLayer` into the text stream view.
    @cxx
    @implementation
    public static func writeLayersView(
        _ ts: WebCore.TextStreamView,
        _ rootLayer: borrowing WebCore.RenderLayer,
        _ layer: borrowing WebCore.RenderLayer,
        _ paintRect: WebCore.LayoutRect,
        _ behavior: WebCore.RenderAsTextFlags
    ) {
        writeLayersBody(ts, rootLayer, layer, paintRect, behavior)
    }

    /// Writes the layer tree and selection for `renderer` into the text stream view.
    @cxx
    @implementation
    public static func writeLayersAndSelectionView(
        _ ts: WebCore.TextStreamView,
        _ renderer: borrowing WebCore.RenderBox,
        _ behavior: WebCore.RenderAsTextFlags
    ) {
        guard let layer = renderer.layer() else {
            return
        }
        writeLayersBody(ts, layer, layer, layer.rect(), behavior)
        writeSelection(ts, renderer)
    }
}
