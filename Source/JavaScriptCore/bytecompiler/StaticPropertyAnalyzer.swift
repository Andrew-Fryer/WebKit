// Copyright (C) 2013 Apple Inc. All rights reserved.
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
// Copyright (C) 2013 Apple Inc. All rights reserved.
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

// Used for flow-insensitive static analysis of the number of properties assigned to an object.
// We use this analysis with other runtime data to produce an optimization guess. This analysis
// is understood to be lossy, and it's OK if it turns out to be wrong sometimes.
struct StaticPropertyAnalyzer: ~Copyable {
    // Reference count indicates number of live registers that alias this object.
    private struct PropertyPut: GeneratorMapKey {
        let rawValue: UInt64

        var hashBits: UInt64 { rawValue }
    }

    private struct Analysis {
        let instructionOffset: Int
        // How many distinct properties were put on the object (`propertiesPut` holds which), the C++ set's size.
        var propertyCount: UInt32 = 0
        var refCount: Int32 = 0
    }

    // Both tables are owned alone (no copy-on-write check per access).
    private var analyses = UniqueArray<Analysis>()
    // The analysis of each register, by `slot(of:)`, -1 for none; `mappedCount` of them are not -1.
    private var analysisForRegister = UniqueArray<Int32>()
    private var mappedCount = 0
    // Every analysis's properties, as the analysis in the high half and the property index in the low: one set for
    // the generator, kept with its storage, where a set per analysis allocated for each object given a property.
    private var propertiesPut = GeneratorMap<PropertyPut, Void>()
    // Whether `propertiesPut` was added to since the last `removeAll`, which then reads the set only if so.
    private var hasPutProperties = false

    // Empties the analyzer for the next generator, keeping its tables' storage (GeneratorScratch).
    mutating func removeAll() {
        analyses.removeAll()
        analysisForRegister.removeAll()
        mappedCount = 0
        guard hasPutProperties else {
            assert(propertiesPut.count == 0)
            return
        }
        propertiesPut.removeAll()
        hasPutProperties = false
    }

    var retainedBytes: Int {
        analyses.capacity &* MemoryLayout<Analysis>.stride &+ analysisForRegister.capacity &* MemoryLayout<Int32>.stride
            &+ propertiesPut.retainedBytes
    }

    // Locals (negative offsets) and arguments interleaved, so both stay dense. Constants have no analysis: their
    // slots are past the table, and only a register that is written gets one.
    @inline(always)
    private static func slot(of register: Int32) -> Int {
        register < 0 ? Int(~register) &* 2 : Int(register) &* 2 &+ 1
    }

    private func analysisIndex(for register: Int32) -> Int? {
        let slot = Self.slot(of: register)
        guard slot < analysisForRegister.count else { return nil }
        let analysis = analysisForRegister[slot]
        return analysis < 0 ? nil : Int(analysis)
    }

    private mutating func newAnalysis(_ instructionOffset: Int) -> Int {
        analyses.append(Analysis(instructionOffset: instructionOffset))
        return analyses.count - 1
    }

    private mutating func setAnalysis(_ analysis: Int, for register: Int32) {
        analyses[analysis].refCount += 1
        let slot = Self.slot(of: register)
        if slot >= analysisForRegister.count {
            while analysisForRegister.count <= slot {
                analysisForRegister.append(-1)
            }
        }
        let previous = analysisForRegister[slot]
        analysisForRegister[slot] = Int32(analysis)
        if previous >= 0 {
            analyses[Int(previous)].refCount -= 1
        } else {
            mappedCount += 1
        }
    }

    private mutating func removeAnalysis(for register: Int32) {
        let slot = Self.slot(of: register)
        guard slot < analysisForRegister.count, analysisForRegister[slot] >= 0 else { return }
        analyses[Int(analysisForRegister[slot])].refCount -= 1
        analysisForRegister[slot] = -1
        mappedCount -= 1
    }

    mutating func createThis(_ dst: RegisterID, instructionAt instructionOffset: Int) {
        // Can't have two 'this' in the same constructor.
        assert(analysisIndex(for: dst.index) == nil)
        if analysisIndex(for: dst.index) == nil {
            setAnalysis(newAnalysis(instructionOffset), for: dst.index)
        }
    }

    mutating func newObject<Sink: BytecodeInstructionSink & ~Copyable>(
        _ dst: RegisterID,
        instructionAt instructionOffset: Int,
        sink: inout Sink,
        context: inout Sink.Context
    ) {
        let analysis = newAnalysis(instructionOffset)
        if let previous = analysisIndex(for: dst.index) {
            kill(previous, extraReferences: 0, sink: &sink, context: &context)
        }
        setAnalysis(analysis, for: dst.index)
    }

    // propertyIndex is an index into a uniqued set of strings.
    mutating func putById(_ dst: RegisterID, propertyIndex: UInt32) {
        guard mappedCount != 0, let analysis = analysisIndex(for: dst.index) else {
            return
        }
        hasPutProperties = true
        if propertiesPut.insert(PropertyPut(rawValue: UInt64(UInt32(analysis)) << 32 | UInt64(propertyIndex))) {
            analyses[analysis].propertyCount += 1
        }
    }

    mutating func mov<Sink: BytecodeInstructionSink & ~Copyable>(
        _ dst: RegisterID,
        _ src: RegisterID,
        sink: inout Sink,
        context: inout Sink.Context
    ) {
        // No register has an analysis: the kill below would find none either.
        guard mappedCount != 0 else {
            return
        }
        guard let analysis = analysisIndex(for: src.index) else {
            kill(dst, sink: &sink, context: &context)
            return
        }

        if let previous = analysisIndex(for: dst.index) {
            // The analysis being moved counts as one more alias while the previous one is killed.
            kill(previous, extraReferences: previous == analysis ? 1 : 0, sink: &sink, context: &context)
        }
        setAnalysis(analysis, for: dst.index)
    }

    private mutating func kill<Sink: BytecodeInstructionSink & ~Copyable>(
        _ analysis: Int,
        extraReferences: Int32,
        sink: inout Sink,
        context: inout Sink.Context
    ) {
        // Aliases for this object still exist, so it might acquire more properties.
        if analyses[analysis].refCount + extraReferences != 1 {
            return
        }
        record(analyses[analysis], sink: &sink, context: &context)
    }

    mutating func kill<Sink: BytecodeInstructionSink & ~Copyable>(_ dst: RegisterID, sink: inout Sink, context: inout Sink.Context) {
        // We observe kills in order to avoid piling on properties to an object after
        // its bytecode register has been recycled.
        //
        // Consider these cases:
        //
        // (1) Aliased temporary
        // var o1 = { name: name };
        // var o2 = { name: name };
        //
        // (2) Aliased local -- no control flow
        // var local;
        // local = new Object;
        // local.name = name;
        // ...
        //
        // local = lookup();
        // local.didLookup = true;
        // ...
        //
        // (3) Aliased local -- control flow
        // var local;
        // if (condition)
        //     local = { };
        // else {
        //     local = new Object;
        // }
        // local.name = name;
        //
        // (Note: our default codegen for "new Object" looks like case (3).)
        //
        // Case (1) is easy because temporaries almost never survive across control flow.
        //
        // Cases (2) and (3) are hard. Case (2) should kill "local", while case (3) should
        // not. There is no great way to solve these cases with simple static analysis.
        //
        // Since this is a simple static analysis, we just try to catch the simplest cases,
        // so we accept kills to any registers except for registers that have no inferred
        // properties yet.

        guard mappedCount != 0, let analysis = analysisIndex(for: dst.index) else {
            return
        }
        if analyses[analysis].propertyCount == 0 {
            return
        }

        kill(analysis, extraReferences: 0, sink: &sink, context: &context)
        removeAnalysis(for: dst.index)
    }

    // Each analysis is recorded at most once, into its own instruction, so the order of the registers does not change
    // what is written.
    mutating func kill<Sink: BytecodeInstructionSink & ~Copyable>(sink: inout Sink, context: inout Sink.Context) {
        for slot in 0..<analysisForRegister.count where analysisForRegister[slot] >= 0 {
            let analysis = Int(analysisForRegister[slot])
            // The register's alias still counts while its analysis is killed.
            kill(analysis, extraReferences: 0, sink: &sink, context: &context)
            analyses[analysis].refCount -= 1
        }
        analysisForRegister.removeAll()
        mappedCount = 0
    }

    private func record<Sink: BytecodeInstructionSink & ~Copyable>(_ analysis: Analysis, sink: inout Sink, context: inout Sink.Context) {
        let offset = analysis.instructionOffset
        let size = analysis.propertyCount
        let opcodeSize = OpcodeSize(ofInstructionStartingWith: sink.instructionByte(at: offset, in: &context))
        let opcodeID = OpcodeID(rawValue: sink.instructionByte(at: offset + opcodeSize.firstOperandOffset - 1, in: &context))
        switch opcodeID {
        case OpNewObject.opcodeID:
            OpNewObject.setInlineCapacity(size, inInstructionAt: offset, of: &sink, context: &context) { 255 }
        case OpCreateThis.opcodeID:
            OpCreateThis.setInlineCapacity(size, inInstructionAt: offset, of: &sink, context: &context) { 255 }
        default:
            assertionFailure()
        }
    }
}
