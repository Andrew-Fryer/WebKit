// Copyright (C) 2017 Igalia S.L.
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

internal import wtf

private let cairoBase64Alphabet: [UInt8] = [
    0x41, 0x42, 0x43, 0x44, 0x45, 0x46, 0x47, 0x48, 0x49, 0x4A, 0x4B, 0x4C, 0x4D, 0x4E, 0x4F, 0x50,
    0x51, 0x52, 0x53, 0x54, 0x55, 0x56, 0x57, 0x58, 0x59, 0x5A, 0x61, 0x62, 0x63, 0x64, 0x65, 0x66,
    0x67, 0x68, 0x69, 0x6A, 0x6B, 0x6C, 0x6D, 0x6E, 0x6F, 0x70, 0x71, 0x72, 0x73, 0x74, 0x75, 0x76,
    0x77, 0x78, 0x79, 0x7A, 0x30, 0x31, 0x32, 0x33, 0x34, 0x35, 0x36, 0x37, 0x38, 0x39, 0x2B, 0x2F,
]

@_expose(Cxx)
@used
func cairoEncodePNGBytesToBase64(_ pngBytes: consuming WTF.String) -> WTF.String {
    if pngBytes.isEmpty() {
        return WTF.String()
    }
    guard pngBytes.is8Bit() else {
        return WTF.String()
    }

    let input: Span<WTF.Latin1Character> = pngBytes.span8()
    let inputCount = input.count
    let encodedCount = ((inputCount + 2) / 3) * 4

    var output: [UInt8] = []
    output.reserveCapacity(encodedCount)

    var index = 0
    while index + 3 <= inputCount {
        let b0 = input[index].value
        let b1 = input[index + 1].value
        let b2 = input[index + 2].value
        output.append(cairoBase64Alphabet[Int(b0 >> 2)])
        output.append(cairoBase64Alphabet[Int(((b0 & 0x03) << 4) | (b1 >> 4))])
        output.append(cairoBase64Alphabet[Int(((b1 & 0x0F) << 2) | (b2 >> 6))])
        output.append(cairoBase64Alphabet[Int(b2 & 0x3F)])
        index += 3
    }

    let remaining = inputCount - index
    if remaining == 1 {
        let b0 = input[index].value
        output.append(cairoBase64Alphabet[Int(b0 >> 2)])
        output.append(cairoBase64Alphabet[Int((b0 & 0x03) << 4)])
        output.append(0x3D)
        output.append(0x3D)
    } else if remaining == 2 {
        let b0 = input[index].value
        let b1 = input[index + 1].value
        output.append(cairoBase64Alphabet[Int(b0 >> 2)])
        output.append(cairoBase64Alphabet[Int(((b0 & 0x03) << 4) | (b1 >> 4))])
        output.append(cairoBase64Alphabet[Int((b1 & 0x0F) << 2)])
        output.append(0x3D)
    }

    return WTF.String(WTF.latin1CharactersOfBytes(output.span))
}
