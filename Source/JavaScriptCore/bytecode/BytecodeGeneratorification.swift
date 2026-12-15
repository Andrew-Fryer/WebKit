// Copyright (C) 2016 Yusuke Suzuki <utatane.tea@gmail.com>
// Copyright (C) 2016-2026 Apple Inc. All rights reserved.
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

internal import JSCSwiftBoundary

// performGeneratorification: the generator function's body becomes a state machine. The liveness at each yield stays
// C++ (GA1, GeneratorLivenessAnalysis), with the forward pass that bounds the slots each save writes, read back by value.
extension BytecodeGenerator {
    private struct YieldData {
        var point = 0
        var argument = JSC.VirtualRegister()
        var liveLocals: UInt32 = 0
        var numberOfSlots: UInt32 = 0
    }

    mutating func performGeneratorification(in context: inout GeneratorContext) {
        // The constructor's scan, over the stream as the generator left it.
        var enterPoint = 0
        var yields = UniqueArray<YieldData>()
        var frameData: (point: Int, operands: OpCreateGeneratorFrameEnvironment.Operands)?
        var offset = 0
        let end = sink.instructionPosition(in: &context)
        while offset < end {
            let size = OpcodeSize(ofInstructionStartingWith: sink.instructionByte(at: offset, in: &context))
            switch OpcodeID(rawValue: sink.instructionByte(at: offset + size.firstOperandOffset - 1, in: &context)) {
            case .enter:
                enterPoint = offset
            case .yield:
                let bytecode = OpYield.decode(at: offset, of: &sink, context: &context)
                let index = Int(bytecode.yieldPoint)
                while index >= yields.count {
                    yields.append(YieldData())
                }
                yields[index].point = offset
                yields[index].argument = bytecode.argument
            case .createGeneratorFrameEnvironment:
                frameData = (offset, OpCreateGeneratorFrameEnvironment.decode(at: offset, of: &sink, context: &context))
            default:
                break
            }
            offset += Int(context.instructionLength(UInt32(offset)))
        }

        // We calculate the liveness at each merge point. This gives us the information which registers should be saved and resumed conservatively.
        for index in yields.indices {
            JSC.bytecodeGeneratorSetYieldPoint(&context, UInt32(index), UInt32(yields[index].point))
        }
        context.computeGeneratorLiveness(UInt32(yields.count))
        for index in yields.indices {
            yields[index].liveLocals = context.liveLocalCount(UInt32(index))
            yields[index].numberOfSlots = context.generatorSlotCount(UInt32(index))
        }

        var rewriter = BytecodeRewriter()

        // Setup the global switch for the generator.
        let nextToEnterPoint = enterPoint + Int(context.instructionLength(UInt32(enterPoint)))
        let switchTableIndex = context.addSwitchJumpTable()
        let state = generatorArgument(.State).virtualRegister
        context.initSimpleJumpTable(switchTableIndex, 0, UInt32(yields.count + 1), false)
        rewriter.insertFragmentBefore(nextToEnterPoint, in: &context) { fragment, context in
            OpSwitchImm.emit(into: &fragment, context: &context, tableIndex: switchTableIndex, scrutinee: state)
        }

        let firstScopeOffset = context.symbolTableScopeSize(generatorFrameSymbolTable)
        var maxLiveLocals: UInt32 = 0
        for index in yields.indices {
            maxLiveLocals = max(maxLiveLocals, yields[index].liveLocals)
        }
        if maxLiveLocals != 0 {
            context.symbolTableDidUseScopeOffset(generatorFrameSymbolTable, firstScopeOffset + maxLiveLocals - 1)
        }

        let scope = generatorArgument(.Frame).virtualRegister
        for yieldIndex in yields.indices {
            let data = yields[yieldIndex]
            var liveLocalsIndex: UInt32 = 0
            var firstValueProfile: UInt32 = 0
            if data.numberOfSlots != 0 {
                liveLocalsIndex = context.addLiveLocalsBitVector(UInt32(yieldIndex))
            }
            if data.liveLocals != 0 {
                firstValueProfile = nextValueProfileIndex(in: &context)
                for _ in 1..<data.liveLocals {
                    _ = nextValueProfileIndex(in: &context)
                }
            }

            rewriter.insertFragmentBefore(data.point, in: &context) { fragment, context in
                if data.numberOfSlots != 0 {
                    OpSaveGeneratorLocals.emit(
                        into: &fragment,
                        context: &context,
                        scope: scope,
                        liveLocals: liveLocalsIndex,
                        firstScopeOffset: firstScopeOffset,
                        numberOfSlots: data.numberOfSlots
                    )
                }
                OpRet.emit(into: &fragment, context: &context, value: data.argument)
            }

            rewriter.replaceBytecodeWithFragment(data.point, in: &context) { fragment, context in
                if data.liveLocals != 0 {
                    OpRestoreGeneratorLocals.emit(
                        into: &fragment,
                        context: &context,
                        scope: scope,
                        liveLocals: liveLocalsIndex,
                        firstScopeOffset: firstScopeOffset,
                        valueProfile: firstValueProfile
                    )
                }
            }
        }

        if let frameData {
            let isEmpty = context.symbolTableScopeSize(generatorFrameSymbolTable) == 0
            rewriter.replaceBytecodeWithFragment(frameData.point, in: &context) { fragment, context in
                let operands = frameData.operands
                if isEmpty {
                    // This will cause us to put jsUndefined() into the generator frame's scope value.
                    OpMov.emit(into: &fragment, context: &context, dst: operands.dst, src: operands.initialValue)
                } else {
                    OpCreateLexicalEnvironment.emit(
                        into: &fragment,
                        context: &context,
                        dst: operands.dst,
                        scope: operands.scope,
                        symbolTable: operands.symbolTable,
                        initialValue: operands.initialValue
                    )
                }
            }
        }

        // The switch's table: original offsets (jumpTable.add), then adjustJumpTargetsInFragment's relative targets.
        // Key 0 is the entry, key n + 1 the nth yield.
        rewriter.execute(in: &context) { rewriter, context in
            let point = BytecodeRewriter.InsertionPoint(bytecodeOffset: Int32(nextToEnterPoint), position: .before)
            for insertion in 0..<rewriter.insertionCount where rewriter.insertionIncludesBranch(insertion, at: point) {
                let switchOffset = rewriter.finalOffset(ofInsertion: insertion)
                for key in 0...yields.count {
                    let target = key == 0 ? nextToEnterPoint : yields[key - 1].point
                    context.setSimpleJumpTableOffset(
                        switchTableIndex,
                        UInt32(key),
                        rewriter.adjustAbsoluteOffset(Int32(target)) - switchOffset
                    )
                }
                context.setSimpleJumpTableDefault(
                    switchTableIndex,
                    rewriter.adjustAbsoluteOffset(Int32(nextToEnterPoint)) - switchOffset
                )
            }
        }
    }
}
