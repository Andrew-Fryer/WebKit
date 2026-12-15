// Copyright (C) 2008-2023, 2026 Apple Inc. All rights reserved.
// Copyright (C) 2008 Cameron Zwarich <cwzwarich@uwaterloo.ca>
// Copyright (C) 2012 Igalia, S.L.
//
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions
// are met:
//
// 1.  Redistributions of source code must retain the above copyright
//     notice, this list of conditions and the following disclaimer.
// 2.  Redistributions in binary form must reproduce the above copyright
//     notice, this list of conditions and the following disclaimer in the
//     documentation and/or other materials provided with the distribution.
// 3.  Neither the name of Apple Inc. ("Apple") nor the names of
//     its contributors may be used to endorse or promote products derived
//     from this software without specific prior written permission.
//
// THIS SOFTWARE IS PROVIDED BY APPLE AND ITS CONTRIBUTORS "AS IS" AND ANY
// EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE IMPLIED
// WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
// DISCLAIMED. IN NO EVENT SHALL APPLE OR ITS CONTRIBUTORS BE LIABLE FOR ANY
// DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES
// (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
// LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND
// ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
// (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF
// THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
//
// Copyright (C) 2019 Apple Inc. All rights reserved.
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
//
// Copyright (C) 2008-2019 Apple Inc. All rights reserved.
//
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions
// are met:
//
// 1.  Redistributions of source code must retain the above copyright
//     notice, this list of conditions and the following disclaimer.
// 2.  Redistributions in binary form must reproduce the above copyright
//     notice, this list of conditions and the following disclaimer in the
//     documentation and/or other materials provided with the distribution.
// 3.  Neither the name of Apple Inc. ("Apple") nor the names of
//     its contributors may be used to endorse or promote products derived
//     from this software without specific prior written permission.
//
// THIS SOFTWARE IS PROVIDED BY APPLE AND ITS CONTRIBUTORS "AS IS" AND ANY
// EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE IMPLIED
// WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
// DISCLAIMED. IN NO EVENT SHALL APPLE OR ITS CONTRIBUTORS BE LIABLE FOR ANY
// DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES
// (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
// LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND
// ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
// (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF
// THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.

internal import JSCSwiftBoundary

// The generator's instruction stream. The bytes are the context's, which every call takes `inout`; the labels and the
// last instruction, which the peephole optimizations read, are kept here.
struct GeneratorInstructionSink: ~Copyable {
    // The last instruction emitted, unless `opcodeID` is op_debug: a label was placed after it, or something
    // rewrote it.
    struct LastInstruction {
        var opcodeID = OpcodeID.debug
        var offset = 0
        // The size it was emitted in, so the peephole optimizations read its operands with no read of its prefix.
        var size = OpcodeSize.narrow
    }

    var labels = LabelPool()
    var lastInstruction = LastInstruction()

    var lastOpcodeID: OpcodeID { lastInstruction.opcodeID }

    var canDoPeepholeOptimization: Bool { lastInstruction.opcodeID != .debug }

    mutating func disablePeepholeOptimization() {
        lastInstruction.opcodeID = .debug
    }

    mutating func rewind(context: inout JSC.BytecodeGeneratorContext) {
        precondition(lastInstruction.offset < instructionPosition(in: &context))
        disablePeepholeOptimization()
        context.rewind(UInt32(lastInstruction.offset))
    }

    // Places `label` at the end of the stream.
    mutating func place(_ label: Label, context: inout JSC.BytecodeGeneratorContext) {
        setLocation(of: label, to: UInt32(instructionPosition(in: &context)), context: &context)
        lastInstruction.opcodeID = .debug
    }

    // Sets the label's location, and patches the jumps emitted to it so far.
    mutating func setLocation(of label: Label, to location: UInt32, context: inout JSC.BytecodeGeneratorContext) {
        var next = labels.setLocation(label, location)
        while next >= 0 {
            let jump = labels.jump(next)
            let target = Int32(truncatingIfNeeded: location &- UInt32(jump.instructionOffset))
            setJumpTarget(target, of: jump.opcodeID, at: jump.instructionOffset, size: jump.size, context: &context)
            next = jump.next
        }
    }

    // Patches the jump the label pool recorded with its opcode and size: no read of the stream.
    private mutating func setJumpTarget(
        _ target: Int32,
        of opcodeID: OpcodeID,
        at offset: Int,
        size: OpcodeSize,
        context: inout JSC.BytecodeGeneratorContext
    ) {
        var isOutOfLine = false
        switch opcodeID {
        case OpJmp.opcodeID:
            OpJmp.setTargetLabel(target, inInstructionAt: offset, size: size, of: &self, context: &context) {
                isOutOfLine = true
                return 0
            }
        case OpJtrue.opcodeID:
            OpJtrue.setTargetLabel(target, inInstructionAt: offset, size: size, of: &self, context: &context) {
                isOutOfLine = true
                return 0
            }
        case OpJfalse.opcodeID:
            OpJfalse.setTargetLabel(target, inInstructionAt: offset, size: size, of: &self, context: &context) {
                isOutOfLine = true
                return 0
            }
        case OpJeqNull.opcodeID:
            OpJeqNull.setTargetLabel(target, inInstructionAt: offset, size: size, of: &self, context: &context) {
                isOutOfLine = true
                return 0
            }
        case OpJneqNull.opcodeID:
            OpJneqNull.setTargetLabel(target, inInstructionAt: offset, size: size, of: &self, context: &context) {
                isOutOfLine = true
                return 0
            }
        case OpJundefinedOrNull.opcodeID:
            OpJundefinedOrNull.setTargetLabel(target, inInstructionAt: offset, size: size, of: &self, context: &context) {
                isOutOfLine = true
                return 0
            }
        case OpJnundefinedOrNull.opcodeID:
            OpJnundefinedOrNull.setTargetLabel(target, inInstructionAt: offset, size: size, of: &self, context: &context) {
                isOutOfLine = true
                return 0
            }
        case OpJeq.opcodeID:
            OpJeq.setTargetLabel(target, inInstructionAt: offset, size: size, of: &self, context: &context) {
                isOutOfLine = true
                return 0
            }
        case OpJstricteq.opcodeID:
            OpJstricteq.setTargetLabel(target, inInstructionAt: offset, size: size, of: &self, context: &context) {
                isOutOfLine = true
                return 0
            }
        case OpJneq.opcodeID:
            OpJneq.setTargetLabel(target, inInstructionAt: offset, size: size, of: &self, context: &context) {
                isOutOfLine = true
                return 0
            }
        case OpJeqPtr.opcodeID:
            OpJeqPtr.setTargetLabel(target, inInstructionAt: offset, size: size, of: &self, context: &context) {
                isOutOfLine = true
                return 0
            }
        case OpJneqPtr.opcodeID:
            OpJneqPtr.setTargetLabel(target, inInstructionAt: offset, size: size, of: &self, context: &context) {
                isOutOfLine = true
                return 0
            }
        case OpJnstricteq.opcodeID:
            OpJnstricteq.setTargetLabel(target, inInstructionAt: offset, size: size, of: &self, context: &context) {
                isOutOfLine = true
                return 0
            }
        case OpJless.opcodeID:
            OpJless.setTargetLabel(target, inInstructionAt: offset, size: size, of: &self, context: &context) {
                isOutOfLine = true
                return 0
            }
        case OpJlesseq.opcodeID:
            OpJlesseq.setTargetLabel(target, inInstructionAt: offset, size: size, of: &self, context: &context) {
                isOutOfLine = true
                return 0
            }
        case OpJgreater.opcodeID:
            OpJgreater.setTargetLabel(target, inInstructionAt: offset, size: size, of: &self, context: &context) {
                isOutOfLine = true
                return 0
            }
        case OpJgreatereq.opcodeID:
            OpJgreatereq.setTargetLabel(target, inInstructionAt: offset, size: size, of: &self, context: &context) {
                isOutOfLine = true
                return 0
            }
        case OpJnless.opcodeID:
            OpJnless.setTargetLabel(target, inInstructionAt: offset, size: size, of: &self, context: &context) {
                isOutOfLine = true
                return 0
            }
        case OpJnlesseq.opcodeID:
            OpJnlesseq.setTargetLabel(target, inInstructionAt: offset, size: size, of: &self, context: &context) {
                isOutOfLine = true
                return 0
            }
        case OpJngreater.opcodeID:
            OpJngreater.setTargetLabel(target, inInstructionAt: offset, size: size, of: &self, context: &context) {
                isOutOfLine = true
                return 0
            }
        case OpJngreatereq.opcodeID:
            OpJngreatereq.setTargetLabel(target, inInstructionAt: offset, size: size, of: &self, context: &context) {
                isOutOfLine = true
                return 0
            }
        case OpJbelow.opcodeID:
            OpJbelow.setTargetLabel(target, inInstructionAt: offset, size: size, of: &self, context: &context) {
                isOutOfLine = true
                return 0
            }
        case OpJbeloweq.opcodeID:
            OpJbeloweq.setTargetLabel(target, inInstructionAt: offset, size: size, of: &self, context: &context) {
                isOutOfLine = true
                return 0
            }
        case OpIteratorCloseCheck.opcodeID:
            OpIteratorCloseCheck.setTargetLabel(target, inInstructionAt: offset, size: size, of: &self, context: &context) {
                isOutOfLine = true
                return 0
            }
        default:
            assertionFailure()
        }

        if isOutOfLine {
            context.addOutOfLineJumpTarget(UInt32(offset), target)
        }
    }
}

extension GeneratorInstructionSink: BytecodeInstructionSink {
    typealias Context = JSC.BytecodeGeneratorContext

    func instructionPosition(in context: inout Context) -> Int {
        Int(context.position())
    }

    // Inlined into each emitter, so what is left is the append's crossing. The append checks that the bytes are one
    // whole instruction in every build; the assert repeats it in Debug, where the trap is in the emitter.
    @inline(always)
    mutating func appendInstruction(_ bytes: Span<UInt8>, to context: inout Context) {
        assert(bytes.isOneInstruction)
        JSC.bytecodeGeneratorAppend(&context, bytes)
    }

    // bytecodeGeneratorPatchOperand checks that the instruction starts at `instructionOffset` and that the bytes are one
    // of its operands at its width, and stores it at its width.
    mutating func patchOperand(
        at offset: Int,
        ofInstructionAt instructionOffset: Int,
        bits: UInt32,
        size: OpcodeSize,
        in context: inout Context
    ) {
        assert(offset >= 0 && offset + size.rawValue <= instructionPosition(in: &context))
        JSC.bytecodeGeneratorPatchOperand(
            &context,
            UInt32(instructionOffset),
            UInt32(offset),
            bits,
            UInt32(size.rawValue)
        )
    }

    func instructionByte(at offset: Int, in context: inout Context) -> UInt8 {
        precondition(offset >= 0 && offset < instructionPosition(in: &context))
        return context.instructionByte(UInt32(offset))
    }

    mutating func recordOpcode(_ opcodeID: OpcodeID, size: OpcodeSize, in context: inout Context) {
        lastInstruction = LastInstruction(opcodeID: opcodeID, offset: instructionPosition(in: &context), size: size)
    }

    mutating func addMetadata(for opcodeID: OpcodeID, in context: inout Context) -> UInt32 {
        context.addMetadata(JSC.OpcodeID(rawValue: UInt32(opcodeID.rawValue)))
    }

    mutating func setUsesCheckpoints(in context: inout Context) {
        context.setHasCheckpoints()
    }

    mutating func addUnresolvedJump(
        to label: Label,
        at instructionOffset: Int,
        opcodeID: OpcodeID,
        size: OpcodeSize,
        in context: inout Context
    ) {
        labels.addUnresolvedJump(to: label, at: instructionOffset, opcodeID: opcodeID, size: size)
    }
}

// The generator's sink, writing each instruction into a buffer at a cursor in the stream instead of appending it: how
// ForInContext.finalize re-emits an instruction in place, written over it in one step when the buffer holds all of it.
struct OverwritingInstructionSink: ~Copyable {
    var base: GeneratorInstructionSink
    let start: Int
    private var replacement = UniqueArray<UInt8>()

    var cursor: Int { start + replacement.count }

    init(base: consuming GeneratorInstructionSink, at start: Int) {
        self.base = base
        self.start = start
    }

    // Writes the buffer over the stream, which checks it once, and gives back the generator's sink.
    consuming func finish(in context: inout Context) -> GeneratorInstructionSink {
        JSC.bytecodeGeneratorOverwriteInstruction(&context, UInt32(start), replacement.span)
        return base
    }
}

extension OverwritingInstructionSink: BytecodeInstructionSink {
    typealias Context = JSC.BytecodeGeneratorContext

    func instructionPosition(in context: inout Context) -> Int {
        cursor
    }

    mutating func appendInstruction(_ bytes: Span<UInt8>, to context: inout Context) {
        precondition(bytes.isOneInstruction)
        for index in bytes.indices {
            replacement.append(bytes[index])
        }
    }

    mutating func patchOperand(
        at offset: Int,
        ofInstructionAt instructionOffset: Int,
        bits: UInt32,
        size: OpcodeSize,
        in context: inout Context
    ) {
        base.patchOperand(at: offset, ofInstructionAt: instructionOffset, bits: bits, size: size, in: &context)
    }

    func instructionByte(at offset: Int, in context: inout Context) -> UInt8 {
        base.instructionByte(at: offset, in: &context)
    }

    mutating func recordOpcode(_ opcodeID: OpcodeID, size: OpcodeSize, in context: inout Context) {
        base.lastInstruction = GeneratorInstructionSink.LastInstruction(opcodeID: opcodeID, offset: cursor, size: size)
    }

    mutating func addMetadata(for opcodeID: OpcodeID, in context: inout Context) -> UInt32 {
        base.addMetadata(for: opcodeID, in: &context)
    }

    mutating func setUsesCheckpoints(in context: inout Context) {
        base.setUsesCheckpoints(in: &context)
    }

    mutating func addUnresolvedJump(
        to label: Label,
        at instructionOffset: Int,
        opcodeID: OpcodeID,
        size: OpcodeSize,
        in context: inout Context
    ) {
        base.addUnresolvedJump(to: label, at: instructionOffset, opcodeID: opcodeID, size: size, in: &context)
    }
}
