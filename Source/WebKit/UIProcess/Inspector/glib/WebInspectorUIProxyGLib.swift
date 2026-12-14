// Copyright (C) 2026 Igalia S.L.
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

private func decodeBase64Character(_ unit: UInt16) -> UInt8? {
    if unit >= 0x41 && unit <= 0x5A {
        return UInt8(unit - 0x41)
    }
    if unit >= 0x61 && unit <= 0x7A {
        return UInt8(unit - 0x61 + 26)
    }
    if unit >= 0x30 && unit <= 0x39 {
        return UInt8(unit - 0x30 + 52)
    }
    if unit == 0x2B {
        return 62
    }
    if unit == 0x2F {
        return 63
    }
    return nil
}

private func decodeBase64(_ input: WTF.String, validatePadding: Bool) -> [UInt8]? {
    let units = input.utf16Units
    if units.isEmpty {
        return []
    }

    var values: [UInt8] = []
    values.reserveCapacity(units.count)
    var equalsSignCount = 0

    for unit in units {
        if unit == 0x3D {
            equalsSignCount += 1
            // There should never be more than 2 padding characters.
            if validatePadding && equalsSignCount > 2 {
                return nil
            }
        } else if let decodedCharacter = decodeBase64Character(unit) {
            if equalsSignCount > 0 {
                return nil
            }
            values.append(decodedCharacter)
        } else {
            return nil
        }
    }

    if values.isEmpty {
        return equalsSignCount > 0 ? nil : []
    }

    // There should be no padding if length is a multiple of 4.
    if validatePadding && equalsSignCount > 0 && (values.count + equalsSignCount) % 4 != 0 {
        return nil
    }

    // Valid data is (n * 4 + [0,2,3]) characters long.
    if values.count % 4 == 1 {
        return nil
    }

    let outputLength = values.count - (values.count + 3) / 4
    if outputLength == 0 {
        return nil
    }

    var output = [UInt8](repeating: 0, count: outputLength)
    var sourceIndex = 0
    var destinationIndex = 0

    if outputLength > 1 {
        while destinationIndex < outputLength - 2 {
            output[destinationIndex] = (values[sourceIndex] << 2) | (values[sourceIndex + 1] >> 4)
            output[destinationIndex + 1] = (values[sourceIndex + 1] << 4) | (values[sourceIndex + 2] >> 2)
            output[destinationIndex + 2] = (values[sourceIndex + 2] << 6) | values[sourceIndex + 3]
            sourceIndex += 4
            destinationIndex += 3
        }
    }

    if destinationIndex < outputLength {
        output[destinationIndex] = (values[sourceIndex] << 2) | (values[sourceIndex + 1] >> 4)
    }

    destinationIndex += 1
    if destinationIndex < outputLength {
        output[destinationIndex] = (values[sourceIndex + 1] << 4) | (values[sourceIndex + 2] >> 2)
    }

    return output
}

private func encodeUTF8Bytes(_ string: WTF.String) -> [UInt8] {
    let units = string.utf16Units
    var bytes: [UInt8] = []
    bytes.reserveCapacity(units.count)

    var index = 0
    while index < units.count {
        let unit = units[index]
        if unit < 0x80 {
            bytes.append(UInt8(unit))
            index += 1
        } else if unit < 0x800 {
            bytes.append(UInt8(0xC0 | (unit >> 6)))
            bytes.append(UInt8(0x80 | (unit & 0x3F)))
            index += 1
        } else if unit >= 0xD800 && unit <= 0xDBFF, index + 1 < units.count {
            let low = units[index + 1]
            if low >= 0xDC00 && low <= 0xDFFF {
                let scalar = 0x10000 + ((UInt32(unit - 0xD800) << 10) | UInt32(low - 0xDC00))
                bytes.append(UInt8(0xF0 | (scalar >> 18)))
                bytes.append(UInt8(0x80 | ((scalar >> 12) & 0x3F)))
                bytes.append(UInt8(0x80 | ((scalar >> 6) & 0x3F)))
                bytes.append(UInt8(0x80 | (scalar & 0x3F)))
                index += 2
            } else {
                bytes.append(contentsOf: [0xEF, 0xBF, 0xBD])
                index += 1
            }
        } else if unit >= 0xD800 && unit <= 0xDFFF {
            bytes.append(contentsOf: [0xEF, 0xBF, 0xBD])
            index += 1
        } else {
            bytes.append(UInt8(0xE0 | (unit >> 12)))
            bytes.append(UInt8(0x80 | ((unit >> 6) & 0x3F)))
            bytes.append(UInt8(0x80 | (unit & 0x3F)))
            index += 1
        }
    }

    return bytes
}

@_expose(Cxx)
final class InspectorSavePayload {
    private let valid: Bool
    private let bytes: [UInt8]

    init(valid: Bool, bytes: [UInt8]) {
        self.valid = valid
        self.bytes = bytes
    }

    @used
    func isValid() -> Bool {
        valid
    }

    @used
    func byteCount() -> UInt64 {
        UInt64(bytes.count)
    }

    @used
    func byteAt(_ index: UInt64) -> UInt8 {
        bytes[Int(index)]
    }
}

@_expose(Cxx)
@used
func inspectorPrepareSavePayload(
    _ content: consuming WTF.String,
    _ base64Encoded: Bool,
    _ validatePadding: Bool
) -> InspectorSavePayload {
    if base64Encoded {
        guard let decodedData = decodeBase64(content, validatePadding: validatePadding) else {
            return InspectorSavePayload(valid: false, bytes: [])
        }
        return InspectorSavePayload(valid: true, bytes: decodedData)
    }

    return InspectorSavePayload(valid: true, bytes: encodeUTF8Bytes(content))
}

@_expose(Cxx)
@used
func inspectorSuggestedSaveFileName(_ urlPath: consuming WTF.String) -> WTF.String {
    // Strip leading / character.
    let units = urlPath.utf16Units
    guard units.count > 1 else {
        return WTF.String(utf16Units: [])
    }
    return WTF.String(utf16Units: Array(units.dropFirst()))
}
