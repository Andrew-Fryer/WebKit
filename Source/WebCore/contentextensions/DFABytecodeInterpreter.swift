// Copyright (C) 2015 Apple Inc. All rights reserved.
// Copyright (C) 2015-2021 Apple Inc. All rights reserved.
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

internal import WebCore_Private.Core.DFABytecode
internal import WebCore_Private.Core.ResourceLoadInfo

private typealias Instruction = WebCore.ContentExtensions.DFABytecodeInstruction

/// A URL character the interpreter matches as one byte: an owned URL's `UInt8`, or a `Latin1Character` of an 8-bit
/// `WTF::String` read in place.
private protocol URLByte {
    var urlByte: UInt8 { get }
}

extension UInt8: URLByte {
    fileprivate var urlByte: UInt8 { self }
}

extension WTF.Latin1Character: URLByte {
    fileprivate var urlByte: UInt8 { value }
}

/// A URL's characters as its `WTF::String` holds them: the interpreter matches Latin-1 characters as they are and
/// 16-bit characters as UTF-8.
enum URLCharacters: Equatable, Sendable {
    case latin1([UInt8])
    case utf16([UInt16])

    // FIXME: Stuffing a UTF-8 string into a Latin1 buffer seems wrong.
    /// The bytes the bytecode is matched against.
    var bytesForMatching: [UInt8] {
        switch self {
        case .latin1(let characters):
            characters
        case .utf16(let units):
            Array(Swift.String(decoding: units, as: Unicode.UTF16.self).utf8)
        }
    }

    var count: Int {
        switch self {
        case .latin1(let characters):
            characters.count
        case .utf16(let units):
            units.count
        }
    }

    subscript(index: Int) -> UInt16 {
        switch self {
        case .latin1(let characters):
            UInt16(characters[index])
        case .utf16(let units):
            units[index]
        }
    }

    /// The index of the slash that ends the URL's host, the first slash after the first colon and two slashes.
    var endOfHost: Int? {
        if case .latin1(let characters) = self {
            return Self.endOfHost(of: characters.span)
        }
        let colon = UInt16(UInt8(ascii: ":"))
        let slash = UInt16(UInt8(ascii: "/"))
        var index = 0
        while index + 2 < count {
            if self[index] == colon && self[index + 1] == slash && self[index + 2] == slash {
                break
            }
            index += 1
        }
        guard index + 2 < count else {
            return nil
        }
        for slashIndex in (index + 3)..<count where self[slashIndex] == slash {
            return slashIndex
        }
        return nil
    }

    /// `endOfHost` over 8-bit characters, read from one span rather than through the enum per character.
    fileprivate static func endOfHost<Character: URLByte>(of characters: Span<Character>) -> Int? {
        let colon = UInt8(ascii: ":")
        let slash = UInt8(ascii: "/")
        let count = characters.count
        var index = 0
        while index + 2 < count {
            if characters[index].urlByte == colon && characters[index + 1].urlByte == slash
                && characters[index + 2].urlByte == slash
            {
                break
            }
            index += 1
        }
        guard index + 2 < count else {
            return nil
        }
        var slashIndex = index + 3
        while slashIndex < count {
            if characters[slashIndex].urlByte == slash {
                return slashIndex
            }
            slashIndex += 1
        }
        return nil
    }

    func hasPrefix(_ other: URLCharacters, length: Int) -> Bool {
        guard count >= length, other.count >= length else {
            return false
        }
        if case .latin1(let characters) = self, case .latin1(let otherCharacters) = other {
            let span = characters.span.extracting(0..<length)
            let otherSpan = otherCharacters.span.extracting(0..<length)
            for index in span.indices where span[index] != otherSpan[index] {
                return false
            }
            return true
        }
        for index in 0..<length where self[index] != other[index] {
            return false
        }
        return true
    }

    /// `hasPrefix(_:length:)` against an 8-bit string's characters read in place, as if they were `.latin1`.
    func hasPrefix(latin1 other: Span<WTF.Latin1Character>, length: Int) -> Bool {
        guard count >= length, other.count >= length else {
            return false
        }
        switch self {
        case .latin1(let characters):
            let span = characters.span
            for index in 0..<length where span[index] != other[index].value {
                return false
            }
        case .utf16(let units):
            for index in 0..<length where units[index] != UInt16(other[index].value) {
                return false
            }
        }
        return true
    }
}

/// Matches URLs against the bytecode `DFABytecodeCompiler` writes: a sequence of DFAs, each starting with its
/// length in bytes.
struct DFABytecodeInterpreter {
    /// A load's actions, in WTF::HashSet<uint64_t> order.
    typealias Actions = OrderedUInt64Set

    private struct Checkpoint {
        static let terminatedBeforeCheckpoint = UInt32.max

        var programCounter: UInt32
        var actions: Actions
    }

    private struct ResumeSlot {
        var url: URLCharacters?
        var flags: UInt32 = 0
        var perDFA: [Checkpoint] = []
    }

    private static let resumeSlotCount = 4

    /// The table size of a set's first insertion.
    private static let smallestTableSize = 8

    private let resumeCacheEnabled: Bool
    private var resumeSlots: [ResumeSlot] = []
    /// The table size each DFA's actions reached at the last match, used as the next match's initial size.
    private var lastDFATableSizes: [Int] = []

    /// With the resume cache, a URL whose scheme and host a recent URL with the same flags shares resumes each DFA
    /// where that URL's path began.
    init(enableResumeCache: Bool = false) {
        resumeCacheEnabled = enableResumeCache
    }

    /// The actions without flags on the first DFA's root, which every URL matches.
    static func actionsMatchingEverything(in bytecode: Span<UInt8>) -> Actions {
        Actions(actionsMatchingEverythingInBytecodeOrder(in: bytecode))
    }

    /// The actions of `actionsMatchingEverything(in:)` in the order the bytecode lists them, repeats included: a caller
    /// whose output shows their order (the display-none style sheet) puts them in an `OrderedIntegerSet` as C++ does.
    static func actionsMatchingEverythingInBytecodeOrder(in bytecode: Span<UInt8>) -> [UInt64] {
        var actions: [UInt64] = []

        let dfaBytecodeLength = bytecode.uint32(at: 0)
        var programCounter = UInt32(MemoryLayout<WebCore.ContentExtensions.DFAHeader>.size)
        while programCounter < dfaBytecodeLength {
            switch bytecode.instruction(at: programCounter) {
            case .AppendAction:
                actions.append(bytecode.consumeAppendAction(&programCounter))
            case .TestFlagsAndAppendAction:
                let instructionLocation = programCounter
                _ = bytecode.consumeResourceFlagsAndInstruction(&programCounter)
                _ = bytecode.consumeAction(&programCounter, instructionLocation: instructionLocation)
            default:
                return actions
            }
        }
        return actions
    }

    mutating func interpret(_ bytecode: Span<UInt8>, url urlCharacters: URLCharacters, flags: UInt32) -> Actions {
        let url = urlCharacters.bytesForMatching
        return interpret(
            bytecode,
            bytes: url.span,
            endOfHost: urlCharacters.endOfHost,
            flags: flags,
            sharesPrefix: { slotURL, length in slotURL?.hasPrefix(urlCharacters, length: length) == true },
            ownedURL: { urlCharacters }
        )
    }

    /// `interpret(_:url:flags:)` for an 8-bit string's characters, read in place: they are copied only into a new
    /// resume slot.
    mutating func interpret(_ bytecode: Span<UInt8>, latin1 url: Span<WTF.Latin1Character>, flags: UInt32) -> Actions {
        interpret(
            bytecode,
            bytes: url,
            endOfHost: URLCharacters.endOfHost(of: url),
            flags: flags,
            sharesPrefix: { slotURL, length in slotURL?.hasPrefix(latin1: url, length: length) == true },
            ownedURL: { .latin1((0..<url.count).map { url[$0].value }) }
        )
    }

    private mutating func interpret<Character: URLByte>(
        _ bytecode: Span<UInt8>,
        bytes url: Span<Character>,
        endOfHost: Int?,
        flags: UInt32,
        sharesPrefix: (URLCharacters?, Int) -> Bool,
        ownedURL: () -> URLCharacters
    ) -> Actions {
        var checkpointURLIndex: UInt32 = 0
        if let endOfHost, endOfHost < UInt32.max {
            checkpointURLIndex = UInt32(endOfHost)
        }

        let canResume =
            checkpointURLIndex != 0
            && findResumeSlot(
                flags: flags,
                prefixLength: Int(checkpointURLIndex) + 1,
                sharesPrefix: sharesPrefix,
                ownedURL: ownedURL
            )
        let recordsCheckpoints = resumeCacheEnabled && checkpointURLIndex != 0 && !canResume

        var actions = Actions()
        var dfaIndex = 0
        var dfaDelta = Actions()

        var programCounter: UInt32 = 0
        while programCounter < bytecode.count {
            let dfaStart = programCounter
            let dfaBytecodeLength = bytecode.uint32(at: programCounter)
            programCounter &+= UInt32(MemoryLayout<WebCore.ContentExtensions.DFAHeader>.size)

            var urlIndex: UInt32 = 0
            var snapshottedThisDFA = false
            let lastTableSize = dfaIndex < lastDFATableSizes.count ? lastDFATableSizes[dfaIndex] : 0
            dfaDelta = Actions(tableSize: lastTableSize > Self.smallestTableSize ? lastTableSize : 0)

            var terminated = false
            if canResume, dfaIndex < resumeSlots[0].perDFA.count {
                let checkpoint = resumeSlots[0].perDFA[dfaIndex]
                actions.merge(checkpoint.actions)
                if checkpoint.programCounter == Checkpoint.terminatedBeforeCheckpoint {
                    terminated = true
                } else {
                    programCounter = checkpoint.programCounter
                    urlIndex = checkpointURLIndex
                    snapshottedThisDFA = true
                }
            } else if dfaStart == 0 {
                // Skip the actions without flags on the DFA root. These are accessed via actionsMatchingEverything.
                skipRoot: while programCounter < dfaBytecodeLength {
                    switch bytecode.instruction(at: programCounter) {
                    case .AppendAction:
                        _ = bytecode.consumeAppendAction(&programCounter)
                    case .TestFlagsAndAppendAction:
                        bytecode.interpretTestFlagsAndAppendAction(&programCounter, flags: flags, actions: &dfaDelta)
                    default:
                        break skipRoot
                    }
                }
                if programCounter >= bytecode.count {
                    if recordsCheckpoints {
                        recordCheckpoint(Checkpoint.terminatedBeforeCheckpoint, actions: dfaDelta)
                    }
                    actions.merge(dfaDelta)
                    break
                }
            }

            // Interpret the bytecode from this DFA.
            // This should always terminate if interpreting correctly compiled bytecode.
            while !terminated {
                if !snapshottedThisDFA && checkpointURLIndex != 0 && urlIndex >= checkpointURLIndex {
                    if recordsCheckpoints {
                        recordCheckpoint(programCounter, actions: dfaDelta)
                    }
                    snapshottedThisDFA = true
                }
                terminated = bytecode.interpretInstruction(&programCounter, url: url, urlIndex: &urlIndex, flags: flags, actions: &dfaDelta)
            }

            if !snapshottedThisDFA && recordsCheckpoints {
                recordCheckpoint(Checkpoint.terminatedBeforeCheckpoint, actions: dfaDelta)
            }
            if dfaIndex < lastDFATableSizes.count {
                lastDFATableSizes[dfaIndex] = dfaDelta.tableSize
            } else {
                lastDFATableSizes.append(dfaDelta.tableSize)
            }
            actions.merge(dfaDelta)
            dfaIndex += 1
            programCounter = dfaStart &+ dfaBytecodeLength
        }

        return actions
    }

    /// Moves the slot of a URL with this URL's first `prefixLength` characters and these flags to the front and
    /// returns true; otherwise makes this URL's slot the front one, dropping the oldest, and returns false.
    private mutating func findResumeSlot(
        flags: UInt32,
        prefixLength: Int,
        sharesPrefix: (URLCharacters?, Int) -> Bool,
        ownedURL: () -> URLCharacters
    ) -> Bool {
        guard resumeCacheEnabled else {
            return false
        }
        if resumeSlots.isEmpty {
            resumeSlots = Array(repeating: ResumeSlot(), count: Self.resumeSlotCount)
        }

        // The slots are read in place: a copy of one would retain its URL and checkpoints.
        for index in resumeSlots.indices {
            if resumeSlots[index].flags == flags, !resumeSlots[index].perDFA.isEmpty,
                sharesPrefix(resumeSlots[index].url, prefixLength)
            {
                resumeSlots.swapAt(0, index)
                return true
            }
        }

        resumeSlots.removeLast()
        resumeSlots.insert(ResumeSlot(url: ownedURL(), flags: flags), at: 0)
        return false
    }

    private mutating func recordCheckpoint(_ programCounter: UInt32, actions: Actions) {
        resumeSlots[0].perDFA.append(Checkpoint(programCounter: programCounter, actions: actions))
    }
}

// MARK: Reading bytecode

extension Span where Element == UInt8 {
    fileprivate func uint8(at index: UInt32) -> UInt8 {
        self[Int(index)]
    }

    fileprivate func uint16(at index: UInt32) -> UInt16 {
        let first = Int(index)
        return UInt16(self[first]) | UInt16(self[first + 1]) << 8
    }

    fileprivate func uint24(at index: UInt32) -> UInt32 {
        UInt32(uint16(at: index)) | UInt32(uint8(at: index + 2)) << 16
    }

    fileprivate func uint32(at index: UInt32) -> UInt32 {
        UInt32(uint16(at: index)) | UInt32(uint16(at: index + 2)) << 16
    }

    fileprivate func instruction(at index: UInt32) -> Instruction? {
        Instruction(rawValue: uint8(at: index) & WebCore.ContentExtensions.DFABytecodeInstructionMask)
    }

    fileprivate func jumpSize(at index: UInt32) -> UInt32 {
        switch uint8(at: index) & WebCore.ContentExtensions.DFABytecodeJumpSizeMask {
        case WebCore.ContentExtensions.DFABytecodeJumpSize.Int8.rawValue:
            1
        case WebCore.ContentExtensions.DFABytecodeJumpSize.Int16.rawValue:
            2
        case WebCore.ContentExtensions.DFABytecodeJumpSize.Int24.rawValue:
            3
        default:
            4
        }
    }

    fileprivate func jumpDistance(at index: UInt32, size: UInt32) -> Int32 {
        switch size {
        case 1:
            Int32(Int8(bitPattern: uint8(at: index)))
        case 2:
            Int32(Int16(bitPattern: uint16(at: index)))
        case 3:
            Int32(uint16(at: index)) | Int32(Int8(bitPattern: uint8(at: index + 2))) << 16
        default:
            Int32(bitPattern: uint32(at: index))
        }
    }

    fileprivate func consumeInteger(_ programCounter: inout UInt32, size: UInt32) -> UInt32 {
        let index = programCounter
        programCounter += size
        switch size {
        case 1:
            return UInt32(uint8(at: index))
        case 2:
            return UInt32(uint16(at: index))
        case 3:
            return uint24(at: index)
        default:
            return uint32(at: index)
        }
    }

    fileprivate func consumeResourceFlagsAndInstruction(_ programCounter: inout UInt32) -> UInt32 {
        let size: UInt32 =
            switch uint8(at: programCounter) & WebCore.ContentExtensions.DFABytecodeFlagsSizeMask {
            case WebCore.ContentExtensions.DFABytecodeFlagsSize.UInt8.rawValue: 1
            case WebCore.ContentExtensions.DFABytecodeFlagsSize.UInt16.rawValue: 2
            case WebCore.ContentExtensions.DFABytecodeFlagsSize.UInt24.rawValue: 3
            default: 4
            }
        programCounter += 1
        return consumeInteger(&programCounter, size: size)
    }

    fileprivate func consumeAction(_ programCounter: inout UInt32, instructionLocation: UInt32) -> UInt32 {
        let size: UInt32 =
            switch uint8(at: instructionLocation) & WebCore.ContentExtensions.DFABytecodeActionSizeMask {
            case WebCore.ContentExtensions.DFABytecodeActionSize.UInt8.rawValue: 1
            case WebCore.ContentExtensions.DFABytecodeActionSize.UInt16.rawValue: 2
            case WebCore.ContentExtensions.DFABytecodeActionSize.UInt24.rawValue: 3
            default: 4
            }
        return consumeInteger(&programCounter, size: size)
    }

    fileprivate func consumeAppendAction(_ programCounter: inout UInt32) -> UInt64 {
        let instructionLocation = programCounter
        programCounter += 1
        return UInt64(consumeAction(&programCounter, instructionLocation: instructionLocation))
    }
}

// MARK: Interpreting instructions

extension Span where Element == UInt8 {
    fileprivate func interpretTestFlagsAndAppendAction(
        _ programCounter: inout UInt32,
        flags: UInt32,
        actions: inout DFABytecodeInterpreter.Actions
    ) {
        let instructionLocation = programCounter
        let flagsToCheck = consumeResourceFlagsAndInstruction(&programCounter)

        let loadTypeFlags = flagsToCheck & WebCore.ContentExtensions.LoadTypeMask
        let loadContextFlags = flagsToCheck & WebCore.ContentExtensions.LoadContextMask
        let resourceTypeFlags = flagsToCheck & WebCore.ContentExtensions.ResourceTypeMask
        let requestMethodFlags = flagsToCheck & WebCore.ContentExtensions.RequestMethodMask

        let loadTypeMatches = loadTypeFlags == 0 || loadTypeFlags & flags != 0
        let loadContextMatches = loadContextFlags == 0 || loadContextFlags & flags != 0
        let resourceTypeMatches = resourceTypeFlags == 0 || resourceTypeFlags & flags != 0
        let requestMethod = flags & WebCore.ContentExtensions.RequestMethodMask
        let requestMethodMatches =
            requestMethodFlags == 0 || requestMethodFlags == requestMethod
            || requestMethod == WebCore.ContentExtensions.RequestMethodMask

        let actionWithoutFlags = consumeAction(&programCounter, instructionLocation: instructionLocation)
        if loadTypeMatches && loadContextMatches && resourceTypeMatches && requestMethodMatches {
            actions.insert(UInt64(flagsToCheck) << 32 | UInt64(actionWithoutFlags))
        }
    }

    /// Interprets the instruction at `programCounter` and returns true when it ends the DFA.
    @inline(always)
    fileprivate func interpretInstruction<Character: URLByte>(
        _ programCounter: inout UInt32,
        url: Span<Character>,
        urlIndex: inout UInt32,
        flags: UInt32,
        actions: inout DFABytecodeInterpreter.Actions
    ) -> Bool {
        // The URL ends in an imaginary null character; bytes compare as signed.
        let character: Int8 = urlIndex < url.count ? Int8(bitPattern: url[Int(urlIndex)].urlByte) : 0

        switch instruction(at: programCounter) {
        case .Terminate:
            return true

        case .CheckValueCaseSensitive, .CheckValueCaseInsensitive:
            if urlIndex > url.count {
                return true
            }

            // Check to see if the next character in the url is the value stored with the bytecode.
            let caseSensitive = instruction(at: programCounter) == .CheckValueCaseSensitive
            let value = caseSensitive ? character : character.asciiLowercased
            let jumpSize = jumpSize(at: programCounter)
            if Int(value) == Int(uint8(at: programCounter + 1)) {
                programCounter &+= UInt32(bitPattern: jumpDistance(at: programCounter + 2, size: jumpSize))
                urlIndex += 1 // This represents an edge in the DFA.
            } else {
                programCounter += 2 + jumpSize
            }

        case .JumpTableCaseSensitive, .JumpTableCaseInsensitive:
            if urlIndex > url.count {
                return true
            }

            let caseSensitive = instruction(at: programCounter) == .JumpTableCaseSensitive
            let value = Int(caseSensitive ? character : character.asciiLowercased)
            let jumpSize = jumpSize(at: programCounter)
            let firstCharacter = Int(uint8(at: programCounter + 1))
            let lastCharacter = Int(uint8(at: programCounter + 2))
            if value >= firstCharacter && value <= lastCharacter {
                let jumpLocation = programCounter &+ 3 &+ UInt32(value - firstCharacter) &* jumpSize
                programCounter &+= UInt32(bitPattern: jumpDistance(at: jumpLocation, size: jumpSize))
                urlIndex += 1 // This represents an edge in the DFA.
            } else {
                // Wraps when corrupted bytecode has its last character before its first.
                programCounter &+= 3 &+ jumpSize &* UInt32(truncatingIfNeeded: lastCharacter - firstCharacter + 1)
            }

        case .CheckValueRangeCaseSensitive, .CheckValueRangeCaseInsensitive:
            if urlIndex > url.count {
                return true
            }

            let caseSensitive = instruction(at: programCounter) == .CheckValueRangeCaseSensitive
            let value = Int(caseSensitive ? character : character.asciiLowercased)
            let jumpSize = jumpSize(at: programCounter)
            if value >= Int(uint8(at: programCounter + 1)) && value <= Int(uint8(at: programCounter + 2)) {
                programCounter &+= UInt32(bitPattern: jumpDistance(at: programCounter + 3, size: jumpSize))
                urlIndex += 1 // This represents an edge in the DFA.
            } else {
                programCounter += 3 + jumpSize
            }

        case .Jump:
            if urlIndex >= url.count {
                return true
            }

            programCounter &+= UInt32(bitPattern: jumpDistance(at: programCounter + 1, size: jumpSize(at: programCounter)))
            urlIndex += 1 // This represents an edge in the DFA.

        case .AppendAction:
            actions.insert(consumeAppendAction(&programCounter))

        case .TestFlagsAndAppendAction:
            interpretTestFlagsAndAppendAction(&programCounter, flags: flags, actions: &actions)

        default:
            preconditionFailure("Invalid bytecode.")
        }
        return false
    }
}

extension OrderedUInt64Set {
    /// `formUnion(_:)`, taking `other` whole when this set is empty: a match's actions are a set, and their order is
    /// sorted away before they are used.
    fileprivate mutating func merge(_ other: Self) {
        if isEmpty {
            self = other
        } else {
            formUnion(other)
        }
    }
}

extension Int8 {
    fileprivate var asciiLowercased: Int8 {
        self >= 0x41 && self <= 0x5A ? self | 0x20 : self
    }
}
