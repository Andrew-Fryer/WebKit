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

// The Swift half of the emitter round-trip test (BytecodeEmitterRoundTripTest.cpp), compiled into the test's own
// module, apart from JSCSwift. BytecodeEmitterRoundTripDriver.swift, generated beside it, holds the opcode dispatch.

internal import JSCEmitterRoundTripBoundary
internal import JSCSwiftBoundary
internal import JavaScriptCore_Private.Cxx

// MARK: The sink of the round trip

// A sink over an array of bytes, which the test reads back: the second conformer of BytecodeInstructionSink.
struct BufferSink: BytecodeInstructionSink {
    typealias Label = Int

    // The bytes are the sink's own: its context holds nothing.
    struct Context {}

    var bytes: [UInt8] = []
    var lastOpcode: UInt32 = .max
    var usesCheckpoints = false
    var nextMetadataID: UInt32 = 0
    var unresolvedJumps: [(label: Int, offset: Int)] = []

    func instructionPosition(in context: inout Context) -> Int {
        bytes.count
    }

    mutating func appendInstruction(_ span: Span<UInt8>, to context: inout Context) {
        for index in span.indices {
            bytes.append(span[index])
        }
    }

    mutating func patchOperand(
        at offset: Int,
        ofInstructionAt instructionOffset: Int,
        bits: UInt32,
        size: OpcodeSize,
        in context: inout Context
    ) {
        for byte in 0..<size.rawValue {
            bytes[offset + byte] = UInt8(truncatingIfNeeded: bits >> (byte * 8))
        }
    }

    func instructionByte(at offset: Int, in context: inout Context) -> UInt8 {
        bytes[offset]
    }

    mutating func recordOpcode(_ opcodeID: OpcodeID, size: OpcodeSize, in context: inout Context) {
        lastOpcode = UInt32(opcodeID.rawValue)
    }

    mutating func addMetadata(for opcodeID: OpcodeID, in context: inout Context) -> UInt32 {
        defer { nextMetadataID += 1 }
        return nextMetadataID
    }

    mutating func setUsesCheckpoints(in context: inout Context) {
        usesCheckpoints = true
    }

    mutating func addUnresolvedJump(
        to label: Int,
        at instructionOffset: Int,
        opcodeID: OpcodeID,
        size: OpcodeSize,
        in context: inout Context
    ) {
        unresolvedJumps.append((label, instructionOffset))
    }
}

/// What the C++ test sees of the Swift emitters: a buffer sink, the generated entries (the driver) and the sink's state.
///
/// Public so that the module defines the type's metadata accessor, which the C++ test's copies of it call.
@_expose(Cxx)
public struct EmitterRoundTrip {
    var sink = BufferSink()
    var context = BufferSink.Context()

    @_expose(Cxx)
    init() {}

    @_expose(Cxx)
    mutating func reset(_ firstMetadataID: UInt32) {
        sink = BufferSink()
        sink.nextMetadataID = firstMetadataID
    }

    @_expose(Cxx)
    func byteCount() -> UInt32 {
        UInt32(sink.bytes.count)
    }

    @_expose(Cxx)
    func byte(_ index: UInt32) -> UInt8 {
        sink.bytes[Int(index)]
    }

    @_expose(Cxx)
    func lastOpcode() -> UInt32 {
        sink.lastOpcode
    }

    @_expose(Cxx)
    func usesCheckpoints() -> Bool {
        sink.usesCheckpoints
    }

    @_expose(Cxx)
    func nextMetadataID() -> UInt32 {
        sink.nextMetadataID
    }

    @_expose(Cxx)
    func unresolvedJumpCount() -> UInt32 {
        UInt32(sink.unresolvedJumps.count)
    }

    @_expose(Cxx)
    func unresolvedJumpOffset(_ index: UInt32) -> UInt32 {
        UInt32(sink.unresolvedJumps[Int(index)].offset)
    }

    @_expose(Cxx)
    func unresolvedJumpLabel(_ index: UInt32) -> UInt32 {
        UInt32(sink.unresolvedJumps[Int(index)].label)
    }
}

// MARK: The benchmark's sink

// An operand's bytes, little-endian, as the emitters encode one; a patch writes the first `size` of them.
private func littleEndianOperandBytes(_ bits: UInt32) -> InlineArray<4, UInt8> {
    var bytes = InlineArray<4, UInt8>(repeating: 0)
    for byte in 0..<4 {
        bytes[byte] = UInt8(truncatingIfNeeded: bits >> (byte * 8))
    }
    return bytes
}

// The writer the C++ emitters write into, as the emitters' context, and a sink with no state over it: the shape of the
// generator's, with the context's `append` and `patch` (PLAN: Sink -> context) over the real instruction stream writer.
struct FakeEmitterGeneratorSink: BytecodeInstructionSink {
    typealias Label = Int
    typealias Context = JSC.FakeEmitterContext

    func instructionPosition(in context: inout Context) -> Int {
        Int(context.position())
    }

    mutating func appendInstruction(_ bytes: Span<UInt8>, to context: inout Context) {
        context.append(bytes)
    }

    mutating func patchOperand(
        at offset: Int,
        ofInstructionAt instructionOffset: Int,
        bits: UInt32,
        size: OpcodeSize,
        in context: inout Context
    ) {
        let bytes = littleEndianOperandBytes(bits)
        context.patch(UInt32(offset), bytes.span.extracting(0..<size.rawValue))
    }

    func instructionByte(at offset: Int, in context: inout Context) -> UInt8 {
        context.instructionByte(UInt32(offset))
    }

    mutating func recordOpcode(_ opcodeID: OpcodeID, size: OpcodeSize, in context: inout Context) {
        context.recordOpcodeID(UInt32(opcodeID.rawValue))
    }

    mutating func addMetadata(for opcodeID: OpcodeID, in context: inout Context) -> UInt32 {
        context.addMetadata(UInt32(opcodeID.rawValue))
    }

    mutating func setUsesCheckpoints(in context: inout Context) {
        context.setUsesCheckpoints()
    }

    mutating func addUnresolvedJump(
        to label: Int,
        at instructionOffset: Int,
        opcodeID: OpcodeID,
        size: OpcodeSize,
        in context: inout Context
    ) {
        context.noteUnresolvedJump(UInt32(label), UInt32(instructionOffset))
    }
}

// The benchmark's sink in production's append form: the free function over the span, as bytecodeGeneratorAppend is.
struct FakeEmitterProdSink: BytecodeInstructionSink {
    typealias Label = Int
    typealias Context = JSC.FakeEmitterContext

    func instructionPosition(in context: inout Context) -> Int {
        Int(context.position())
    }

    mutating func appendInstruction(_ bytes: Span<UInt8>, to context: inout Context) {
        JSC.fakeEmitterAppend(&context, bytes)
    }

    mutating func patchOperand(
        at offset: Int,
        ofInstructionAt instructionOffset: Int,
        bits: UInt32,
        size: OpcodeSize,
        in context: inout Context
    ) {
        let bytes = littleEndianOperandBytes(bits)
        context.patch(UInt32(offset), bytes.span.extracting(0..<size.rawValue))
    }

    func instructionByte(at offset: Int, in context: inout Context) -> UInt8 {
        context.instructionByte(UInt32(offset))
    }

    mutating func recordOpcode(_ opcodeID: OpcodeID, size: OpcodeSize, in context: inout Context) {
        context.recordOpcodeID(UInt32(opcodeID.rawValue))
    }

    mutating func addMetadata(for opcodeID: OpcodeID, in context: inout Context) -> UInt32 {
        context.addMetadata(UInt32(opcodeID.rawValue))
    }

    mutating func setUsesCheckpoints(in context: inout Context) {
        context.setUsesCheckpoints()
    }

    mutating func addUnresolvedJump(
        to label: Int,
        at instructionOffset: Int,
        opcodeID: OpcodeID,
        size: OpcodeSize,
        in context: inout Context
    ) {
        context.noteUnresolvedJump(UInt32(label), UInt32(instructionOffset))
    }
}

// E2's floor: the sink keeps the instruction bytes in its own Swift buffer and writes each instruction in place through a
// MutableSpan; the context holds no stream. The buffer grows by doubling.
struct FakeEmitterOwnedSink: BytecodeInstructionSink {
    typealias Label = Int
    typealias Context = JSC.FakeEmitterContext

    var buffer = [UInt8](repeating: 0, count: 16384)
    var position = 0

    func instructionPosition(in context: inout Context) -> Int {
        position
    }

    mutating func appendInstruction(_ bytes: Span<UInt8>, to context: inout Context) {
        let end = position + bytes.count
        if end > buffer.count {
            buffer.append(contentsOf: repeatElement(0, count: max(end, buffer.count * 2) - buffer.count))
        }
        var whole = buffer.mutableSpan
        for index in bytes.indices {
            whole[position + index] = bytes[index]
        }
        position = end
    }

    mutating func patchOperand(
        at offset: Int,
        ofInstructionAt instructionOffset: Int,
        bits: UInt32,
        size: OpcodeSize,
        in context: inout Context
    ) {
        var whole = buffer.mutableSpan
        for byte in 0..<size.rawValue {
            whole[offset + byte] = UInt8(truncatingIfNeeded: bits >> (byte * 8))
        }
    }

    func instructionByte(at offset: Int, in context: inout Context) -> UInt8 {
        buffer[offset]
    }

    mutating func recordOpcode(_ opcodeID: OpcodeID, size: OpcodeSize, in context: inout Context) {
        context.recordOpcodeID(UInt32(opcodeID.rawValue))
    }

    mutating func addMetadata(for opcodeID: OpcodeID, in context: inout Context) -> UInt32 {
        context.addMetadata(UInt32(opcodeID.rawValue))
    }

    mutating func setUsesCheckpoints(in context: inout Context) {
        context.setUsesCheckpoints()
    }

    mutating func addUnresolvedJump(
        to label: Int,
        at instructionOffset: Int,
        opcodeID: OpcodeID,
        size: OpcodeSize,
        in context: inout Context
    ) {
        context.noteUnresolvedJump(UInt32(label), UInt32(instructionOffset))
    }
}

/// The benchmark's mix through one of the sinks: 0 the writer (`FakeEmitterGeneratorSink`), 1 the production sink's
/// spelling (`FakeEmitterProdSink`), 2 the Swift-owned buffer (`FakeEmitterOwnedSink`).
///
/// Returns the bytes the mix wrote: the writer's position, or the owned buffer's.
///
/// `generator` is the C++ test's stack local, and the sinks call only its own members, which reach nothing else.
@_expose(Cxx)
func emitBenchMixSwift(_ generator: inout JSC.FakeEmitterContext, _ sinkKind: Int) -> Int {
    switch sinkKind {
    case 0:
        var sink = FakeEmitterGeneratorSink()
        emitBenchMix(into: &sink, context: &generator)
    case 1:
        var sink = FakeEmitterProdSink()
        emitBenchMix(into: &sink, context: &generator)
    case 2:
        var sink = FakeEmitterOwnedSink()
        emitBenchMix(into: &sink, context: &generator)
        return sink.position
    default:
        preconditionFailure("not a sink kind")
    }
    return Int(generator.position())
}

// MARK: Operand values

// An operand type's value from the raw bits the test sends (the samples of generator/RoundTrip.rb), which
// operandFromRaw in the C++ test turns into the same value. The generated test names each operand's type, so
// `init(roundTripRaw:position:)` is each type's own, and the protocol only gives the enumerations theirs.
protocol RoundTripOperand {}

extension Int32: RoundTripOperand {
    init(roundTripRaw: UInt64, position: Int) { self.init(truncatingIfNeeded: roundTripRaw) }
}

extension UInt32: RoundTripOperand {
    init(roundTripRaw: UInt64, position: Int) { self.init(truncatingIfNeeded: roundTripRaw) }
}

extension UInt8: RoundTripOperand {
    init(roundTripRaw: UInt64, position: Int) { self.init(truncatingIfNeeded: roundTripRaw) }
}

extension Bool: RoundTripOperand {
    init(roundTripRaw: UInt64, position: Int) { self = roundTripRaw != 0 }
}

// A label: the kind in bits 32 and 33, the target relative to the jump in the low 32 bits.
extension BoundLabel: RoundTripOperand where Label == Int {
    static var unplacedLabel: Int { 7 }

    init(roundTripRaw: UInt64, position: Int) {
        let delta = Int(Int32(truncatingIfNeeded: roundTripRaw))
        switch (roundTripRaw >> 32) & 3 {
        case 0:
            self = .offset(Int32(delta))
        case 1:
            self = .placed(at: position + delta)
        default:
            self = .unplaced(Self.unplacedLabel)
        }
    }
}

// The enumerations, as the C++ enumerators' underlying values.
extension RoundTripOperand where Self: RawRepresentable, RawValue: FixedWidthInteger {
    init(roundTripRaw: UInt64, position: Int) {
        guard let value = Self(rawValue: RawValue(truncatingIfNeeded: roundTripRaw)) else {
            preconditionFailure("not an enumerator")
        }
        self = value
    }
}

extension JSC.DebugHookType: RoundTripOperand {}
extension JSC.ErrorTypeWithExtension: RoundTripOperand {}
extension JSC.JSType: RoundTripOperand {}
extension JSC.ProfileTypeBytecodeFlag: RoundTripOperand {}
extension JSC.ResolveType: RoundTripOperand {}

private func enumerator<Enumeration: RawRepresentable>(_ rawValue: Enumeration.RawValue) -> Enumeration {
    guard let value = Enumeration(rawValue: rawValue) else {
        preconditionFailure("not an enumerator")
    }
    return value
}

extension JSC.VirtualRegister: RoundTripOperand {
    init(roundTripRaw: UInt64, position: Int) {
        self.init(Int32(truncatingIfNeeded: roundTripRaw))
    }
}

extension JSC.ResultType: RoundTripOperand {
    init(roundTripRaw: UInt64, position: Int) {
        self.init(UInt8(truncatingIfNeeded: roundTripRaw))
    }
}

// The first type in the low byte, the second in the next.
extension JSC.OperandTypes: RoundTripOperand {
    init(roundTripRaw: UInt64, position: Int) {
        self.init(
            JSC.ResultType(UInt8(truncatingIfNeeded: roundTripRaw)),
            JSC.ResultType(UInt8(truncatingIfNeeded: roundTripRaw >> 8))
        )
    }
}

extension JSC.ECMAMode: RoundTripOperand {
    init(roundTripRaw: UInt64, position: Int) {
        self = Self.fromByte(UInt8(truncatingIfNeeded: roundTripRaw))
    }
}

extension JSC.PrivateFieldPutKind: RoundTripOperand {
    init(roundTripRaw: UInt64, position: Int) {
        self = Self.fromByte(UInt8(truncatingIfNeeded: roundTripRaw))
    }
}

// Bit 0 isDirect, bit 1 isStrict.
extension JSC.PutByIdFlags: RoundTripOperand {
    init(roundTripRaw: UInt64, position: Int) {
        let mode = roundTripRaw & 2 != 0 ? JSC.ECMAMode.strict() : JSC.ECMAMode.sloppy()
        self = roundTripRaw & 1 != 0 ? Self.createDirect(mode) : Self.create(mode)
    }
}

extension JSC.SymbolTableOrScopeDepth: RoundTripOperand {
    init(roundTripRaw: UInt64, position: Int) {
        self = Self.raw(UInt32(truncatingIfNeeded: roundTripRaw))
    }
}

// Resolve type in the low byte, then initialization mode, resolve mode and isStrict, a byte each.
extension JSC.GetPutInfo: RoundTripOperand {
    init(roundTripRaw: UInt64, position: Int) {
        let resolveType: JSC.ResolveType = enumerator(UInt32(truncatingIfNeeded: roundTripRaw & 0xff))
        let initializationMode: JSC.InitializationMode = enumerator(UInt32(truncatingIfNeeded: (roundTripRaw >> 8) & 0xff))
        let resolveMode: JSC.ResolveMode = enumerator(UInt32(truncatingIfNeeded: (roundTripRaw >> 16) & 0xff))
        let ecmaMode = (roundTripRaw >> 24) & 0xff != 0 ? JSC.ECMAMode.strict() : JSC.ECMAMode.sloppy()
        self.init(resolveMode, resolveType, initializationMode, ecmaMode)
    }
}
