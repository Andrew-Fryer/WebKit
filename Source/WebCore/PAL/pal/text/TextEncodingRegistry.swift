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

private import Cxx
private import CxxStdlib
private import Synchronization
public import pal.Core.text.TextCodecBoundaryTypes
internal import wtf
internal import wtf.Core.text.ASCIILiteral

// WTF's Swift module doesn't define this, as B&I's build of WTF's Swift fails once wtf.swift imports one of WTF's own
// clang submodules; WebCore defines its own (TextResourceDecoder.swift).
extension WTF.ASCIILiteral {
    /// Creates an ASCII literal from an ASCII string literal, as `"..."_s` does in C++.
    fileprivate init(_ literal: StaticString) {
        precondition(literal.hasPointerRepresentation && literal.isASCII, "ASCIILiteral needs an ASCII string literal")
        // A StaticString with a pointer representation points to its null-terminated literal in the binary.
        self = unsafe WTF.ASCIILiteral.fromStaticUTF8Unsafe(literal.utf8Start, literal.utf8CodeUnitCount)
    }
}

// The text encoding registry: an encoding name to its canonical name, its codec and its flags.
//
// The answers are `let` data, and the names that lead to them too (TextEncodingExtendedNames.swift has the extended ones). A
// lookup folds ASCII case and takes the first name that matches: a name that is listed twice keeps its first answer.

/// The name an encoding has when no ICU converter decodes it: a null ASCIILiteral, taken from the not-found answer
/// because `ASCIILiteral()` is imported as unsafe.
private let noICUConverterName = PAL.textEncodingNotFound.icuConverterName

/// The answer for the canonical name `name`, decoded by the codec of `kind`, with neither flag.
private func encodingLookup(_ name: StaticString, _ kind: PAL.TextCodecKind) -> PAL.TextEncodingLookup {
    PAL.TextEncodingLookup(
        canonicalName: ASCIILiteral(name),
        codecID: PAL.TextCodecID(kind: kind, singleByte: .ISO_8859_3, cjk: .EUC_JP),
        isJapanese: false,
        backslashAsCurrencySymbol: false,
        icuConverterName: noICUConverterName
    )
}

/// The registry's answer for windows-1252, the default encoding.
public let textEncodingLatin1 = encodingLookup("windows-1252", .Latin1)
/// The registry's answer for UTF-8.
public let textEncodingUTF8 = encodingLookup("UTF-8", .UTF8)
/// The registry's answer for UTF-16LE.
public let textEncodingUTF16LE = encodingLookup("UTF-16LE", .UTF16LE)
/// The registry's answer for UTF-16BE.
public let textEncodingUTF16BE = encodingLookup("UTF-16BE", .UTF16BE)
/// The registry's answer for x-user-defined.
public let textEncodingUserDefined = encodingLookup("x-user-defined", .UserDefined)

/// The base names, which every lookup tries first: each canonical name answers to itself first and then its aliases.
private let baseEncodings: [PAL.TextEncodingLookup] = [
    textEncodingLatin1,
    textEncodingUTF8,
    textEncodingUTF16LE,
    textEncodingUTF16BE,
    textEncodingUserDefined,
]

private let baseEncodingNames: [[Swift.String]] = [
    [
        "windows-1252",
        "ansi_x3.4-1968",
        "ascii",
        "cp1252",
        "cp819",
        "csisolatin1",
        "ibm819",
        "iso-8859-1",
        "iso-ir-100",
        "iso8859-1",
        "iso88591",
        "iso_8859-1",
        "iso_8859-1:1987",
        "l1",
        "latin1",
        "us-ascii",
        "x-cp1252",
    ],
    [
        "UTF-8",
        "unicode-1-1-utf-8",
        "unicode11utf8",
        "unicode20utf8",
        "utf8",
        "x-unicode20utf8",
    ],
    [
        "UTF-16LE",
        "ISO-10646-UCS-2",
        "UCS-2",
        "UTF-16",
        "Unicode",
        "csUnicode",
        "unicodeFEFF",
    ],
    [
        "UTF-16BE",
        "unicodeFFFE",
    ],
    ["x-user-defined"],
]

private func lowerASCII(_ unit: UInt32) -> UInt32 {
    unit >= 0x41 && unit <= 0x5A ? unit | 0x20 : unit
}

private func hashStep(_ hash: UInt32, _ unit: UInt32) -> UInt32 {
    (hash ^ unit) &* 16_777_619
}

/// Names, folded to lower case, in a table of open addressing.
///
/// The first name that is added keeps its answer.
private struct EncodingNameTable: Sendable {
    /// The folded bytes of every name, one after the other.
    private let keys: [UInt8]
    /// Where the name of each entry starts in `keys`; it ends where the next entry's starts.
    private let starts: [Int]
    /// The index in `results` of each entry's answer.
    private let entryResults: [Int]
    /// An entry's index, or -1; the size is a power of two and more than the entries.
    private let slots: [Int]
    let results: [PAL.TextEncodingLookup]

    /// `names` is each name with the index in `results` that it answers to.
    init(names: [(name: Swift.String, result: Int)], results: [PAL.TextEncodingLookup]) {
        var size = 16
        while size < names.count * 2 {
            size *= 2
        }
        var keys: [UInt8] = []
        var starts: [Int] = []
        var entryResults: [Int] = []
        var slots = [Int](repeating: -1, count: size)
        for (name, result) in names {
            let key = Array(name.lowercased().utf8)
            var hash: UInt32 = 2_166_136_261
            for byte in key {
                hash = hashStep(hash, UInt32(byte))
            }
            var slot = Int(hash) & (size - 1)
            var duplicate = false
            while slots[slot] >= 0 {
                let entry = slots[slot]
                if keys[starts[entry]..<(entry + 1 < starts.count ? starts[entry + 1] : keys.count)].elementsEqual(key) {
                    duplicate = true
                    break
                }
                slot = (slot + 1) & (size - 1)
            }
            if duplicate {
                continue
            }
            slots[slot] = starts.count
            starts.append(keys.count)
            keys.append(contentsOf: key)
            entryResults.append(result)
        }
        self.keys = keys
        self.starts = starts
        self.entryResults = entryResults
        self.slots = slots
        self.results = results
    }

    /// The answer for `name`, a name of ASCII characters of any case, or nil.
    ///
    /// `hash` is the hash of `name` with its characters folded to lower case, as `init` hashes the keys.
    func lookup<Unit: FixedWidthInteger & UnsignedInteger>(_ name: Span<Unit>, hash: UInt32) -> PAL.TextEncodingLookup? {
        var slot = Int(hash) & (slots.count - 1)
        while slots[slot] >= 0 {
            let entry = slots[slot]
            let start = starts[entry]
            let end = entry + 1 < starts.count ? starts[entry + 1] : keys.count
            if end - start == name.count {
                var matches = true
                for i in 0..<name.count where UInt32(keys[start + i]) != lowerASCII(UInt32(truncatingIfNeeded: name[i])) {
                    matches = false
                    break
                }
                if matches {
                    return results[entryResults[entry]]
                }
            }
            slot = (slot + 1) & (slots.count - 1)
        }
        return nil
    }
}

/// Each base name with the index in `baseEncodings` of its answer.
private func baseNameEntries() -> [(name: Swift.String, result: Int)] {
    var names: [(name: Swift.String, result: Int)] = []
    for (index, group) in baseEncodingNames.enumerated() {
        for name in group {
            names.append((name, index))
        }
    }
    return names
}

private let baseTable = EncodingNameTable(names: baseNameEntries(), results: baseEncodings)

/// The base names and then the extended ones, built when the first name misses the base names: a name that is in both
/// keeps the base answer: the first name added wins.
///
/// An ICU group's encoding that ICU has no converter for is decoded as UTF-8; `resolveICUConverterName` logs that, once
/// per encoding, as the table is built once. It also gives the name of the converter of an encoding it has one for, which
/// the lookup keeps, so that creating a codec asks ICU nothing.
private let baseAndExtendedTable: EncodingNameTable = {
    var names = baseNameEntries()
    var results = baseEncodings
    for group in textEncodingExtendedGroups {
        var codec = group.codec
        var icuConverterName = noICUConverterName
        if codec.kind == .ICU {
            icuConverterName = PAL.resolveICUConverterName(ASCIILiteral(group.name))
            if icuConverterName.isNull() {
                codec = PAL.TextCodecID(kind: .UTF8, singleByte: .ISO_8859_3, cjk: .EUC_JP)
            }
        }
        let result = results.count
        results.append(
            PAL.TextEncodingLookup(
                canonicalName: ASCIILiteral(group.name),
                codecID: codec,
                isJapanese: group.isJapanese,
                backslashAsCurrencySymbol: group.backslashAsCurrencySymbol,
                icuConverterName: icuConverterName
            )
        )
        names.append((group.name.description, result))
        for alias in group.aliases {
            names.append((alias.description, result))
        }
    }
    return EncodingNameTable(names: names, results: results)
}()

/// Whether the registry has been asked for a name the base names do not hold: from then on `domName` and its neighbours
/// consult the extended names, and `textEncodingNoExtendedNameUsed` answers false.
///
/// Read relaxed: a thread that has not seen the write may use a stale `true`.
private let extendedNameUsed = Atomic<Bool>(false)

private func textEncodingLookup<Unit: FixedWidthInteger & UnsignedInteger>(_ name: Span<Unit>) -> PAL.TextEncodingLookup {
    if name.isEmpty {
        return PAL.textEncodingNotFound
    }
    // One pass: the hash of the folded name, for both tables, and whether any character is not ASCII (a bit above
    // bit 6 in the OR of the characters).
    var hash: UInt32 = 2_166_136_261
    var combined: UInt32 = 0
    for i in 0..<name.count {
        let unit = UInt32(truncatingIfNeeded: name[i])
        combined |= unit
        hash = hashStep(hash, lowerASCII(unit))
    }
    if combined >= 0x80 {
        return PAL.textEncodingNotFound
    }
    // Once a name has missed the base names, one probe of the table of both answers every name.
    if extendedNameUsed.load(ordering: .relaxed) {
        return baseAndExtendedTable.lookup(name, hash: hash) ?? PAL.textEncodingNotFound
    }
    if let found = baseTable.lookup(name, hash: hash) {
        return found
    }
    // A name not in the base names: from now on domName and friends consult the extended names.
    // The flag is stored before the combined table's lazy initialisation, which is harmless: readers wait on that initialisation.
    extendedNameUsed.store(true, ordering: .relaxed)
    return baseAndExtendedTable.lookup(name, hash: hash) ?? PAL.textEncodingNotFound
}

/// The canonical name of `name`, an ASCII name of 8-bit characters, with the codec and flags that go with it.
///
/// `name` is the caller's, allocated and unchanged for the call.
/// FIXME: Take a `Span` parameter once a `std::span` can be received safely (rdar://186723514).
@_expose(Cxx)
public func textEncodingCanonicalID8(_ name: PAL.TextCodecByteSpan) -> PAL.TextEncodingLookup {
    // Safety: the caller keeps the name alive and unchanged for the call.
    let characters = unsafe Span<UInt8>(_unsafeCxxSpan: name)
    return textEncodingLookup(characters)
}

/// The canonical name of `name`, an ASCII name of 8-bit characters, for a Swift caller of another module.
///
/// It is `textEncodingCanonicalID8` on a `Span`, under a name of its own so that it does not call itself.
public func textEncodingLookup8(_ name: Span<UInt8>) -> PAL.TextEncodingLookup {
    textEncodingLookup(name)
}

/// The canonical name of `name`, 16-bit characters, with the codec and flags that go with it.
///
/// A name of more than 63 characters has none.
///
/// `name` is the caller's, allocated and unchanged for the call.
/// FIXME: Take a `Span` parameter once a `std::span` can be received safely (rdar://186723514).
@_expose(Cxx)
public func textEncodingCanonicalID16(_ name: PAL.TextCodecUTF16Span) -> PAL.TextEncodingLookup {
    // Safety: the caller keeps the name alive and unchanged for the call.
    let characters = unsafe Span<UInt16>(_unsafeCxxSpan: name)
    if characters.count > 63 {
        return PAL.textEncodingNotFound
    }
    return textEncodingLookup(characters)
}

/// Whether no lookup has yet needed the extended names.
@_expose(Cxx)
public func textEncodingNoExtendedNameUsed() -> Bool {
    !extendedNameUsed.load(ordering: .relaxed)
}
