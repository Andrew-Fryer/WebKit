# Copyright (C) 2026 Apple Inc. All rights reserved.
#
# Redistribution and use in source and binary forms, with or without
# modification, are permitted provided that the following conditions
# are met:
# 1. Redistributions of source code must retain the above copyright
#    notice, this list of conditions and the following disclaimer.
# 2. Redistributions in binary form must reproduce the above copyright
#    notice, this list of conditions and the following disclaimer in the
#    documentation and/or other materials provided with the distribution.
#
# THIS SOFTWARE IS PROVIDED BY APPLE INC. AND ITS CONTRIBUTORS ``AS IS''
# AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO,
# THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR
# PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL APPLE INC. OR ITS CONTRIBUTORS
# BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
# CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
# SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
# INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
# CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
# ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF
# THE POSSIBILITY OF SUCH DAMAGE.

# The round-trip test of the emitters (API/tests/BytecodeEmitterRoundTripTest.cpp): from BytecodeList.rb, for every
# opcode emitted in BytecodeStructs.h, a C++ table of the opcode's emitters, decoder check and setters
# (BytecodeEmitterRoundTripCases.h), and the Swift driver that dispatches the same opcodes' Swift emitters and setters
# (BytecodeEmitterRoundTripDriver.swift). The operand values the test tries are SAMPLES below, per operand type; the
# first of each is the value the other operands of a case take. Every operand value crosses the language boundary as
# a UInt64 ("raw"), which the two sides' operandFromRaw turn into the operand type.
#
# The opcode mix of the emission benchmark and of the fixed sequence is a text file of "<unprefixed opcode name>
# <count>" lines, whose names are checked against BytecodeList.rb.

module RoundTrip
    def self.u32(value)
        value & 0xffffffff
    end

    # A label: kind in bits 32-33 (0 offset, 1 already placed, 2 not yet placed), the target relative to the jump in
    # the low 32 bits.
    def self.label(kind, delta)
        (kind << 32) | u32(delta)
    end

    # Values on both sides of every limit of Fits.h's encodings: a register's narrow and wide16 limits (locals -128
    # and -32768, arguments 16 and 64, constants 16 + index < 128 and 64 + index < 32768), an unsigned's 8 and 16
    # bits, a signed's 8 and 16 bits, OperandTypes' 4 bits a type, GetPutInfo's field widths.
    SAMPLES = {
        "VirtualRegister" => [-1, -128, -129, -32768, -32769, 0, 15, 16, 63, 64, 100000, -2**31,
            0x40000000, 0x40000000 + 111, 0x40000000 + 112, 0x40000000 + 32703, 0x40000000 + 32704,
            0x7fffffff].map { |v| u32(v) },
        "UInt32" => [0, 1, 255, 256, 65535, 65536, 0xffffffff],
        "Int32" => [0, -1, 127, 128, -128, -129, 32767, 32768, -32768, -32769, 2**31 - 1, -2**31].map { |v| u32(v) },
        "UInt8" => [0, 1, 255],
        "IndexingType" => [0, 1, 255],
        "Bool" => [0, 1],
        "BoundLabel" => [label(0, 8), label(0, 0), label(0, 127), label(0, 128), label(0, -128), label(0, -129),
            label(0, 32767), label(0, 32768), label(0, -32768), label(0, -32769), label(0, 2**31 - 1),
            label(1, -20), label(1, -128), label(1, -129), label(1, -32768), label(1, -32769), label(2, 0)],
        # first | second << 8, each a ResultType's bits: 0x7f is the unknown type, 0 narrow's code for it.
        "OperandTypes" => [0x0101, 0x7f7f, 0x0f0f, 0x1010, 0x0110, 0x1001, 0x7f01, 0x017f, 0x0000, 0x0001, 0x0100],
        "ResultType" => [1, 0, 0x7f, 0xff],
        "ECMAMode" => [0, 1],
        "PrivateFieldPutKind" => [0, 1, 2],
        # bit 0 isDirect, bit 1 isStrict.
        "PutByIdFlags" => [0, 1, 2, 3],
        "SymbolTableOrScopeDepth" => [0, 1, 255, 256, 65535, 65536],
        # resolve type | initialization mode << 8 | resolve mode << 16 | isStrict << 24.
        "GetPutInfo" => [0x00000000, 0x0000000c, 0x00000006, 0x00000100, 0x00000200, 0x00000300, 0x00010000,
            0x01000000, 0x0101030c],
        # The enumerations are tried at their first two enumerators: the values beyond are not all valid.
        "DebugHookType" => [0, 1],
        "ErrorTypeWithExtension" => [0, 1],
        "JSType" => [0, 1],
        "ProfileTypeBytecodeFlag" => [0, 1],
        "ResolveType" => [0, 1, 12],
    }

    def self.kind(type)
        name = type.to_s
        kind = Swift::INTEGER_TYPES[name] || name
        raise "no samples for operand type #{name}" unless SAMPLES.key?(kind)
        kind
    end

    def self.opcodes(bytecode_list)
        DSL::opcodes_filter { |s| s.config[:emit_in_structs_file] && !s.is_wasm? }
    end

    def self.cxx_type(arg)
        arg.instance_variable_get(:@type).to_s
    end

    def self.read_mix(filename, opcodes)
        by_name = Hash[opcodes.map { |opcode| [opcode.unprefixed_name.to_s, opcode] }]
        File.readlines(filename).map(&:strip).reject { |line| line.empty? || line.start_with?("#") }.map do |line|
            name, count = line.split
            raise "#{filename}: #{name} is not an opcode of BytecodeList.rb" unless by_name.key?(name)
            [by_name[name], Integer(count)]
        end
    end

    def self.sample_expression(kind, index, suffix)
        "0x#{SAMPLES[kind][index % SAMPLES[kind].length].to_s(16)}#{suffix}"
    end

    # The operands the emission of the j-th instruction of a sequence takes: the samples in turn.
    def self.sequence_operands(opcode, j, suffix)
        (opcode.args || []).each_with_index.map { |arg, i| sample_expression(kind(arg.instance_variable_get(:@type)), j + i, suffix) }
    end

    def self.base_operands(opcode, suffix)
        (opcode.args || []).map { |arg| sample_expression(kind(arg.instance_variable_get(:@type)), 0, suffix) }
    end
end

class Opcode
    def rt_ident
        name.to_s
    end

    def rt_kinds
        (@args || []).map { |arg| RoundTrip::kind(arg.instance_variable_get(:@type)) }
    end

    def rt_cxx_args(expressions)
        (@args || []).each_with_index.map { |arg, i| "operandFromRaw<#{RoundTrip::cxx_type(arg)}>(gen, #{expressions[i]})" }
    end

    def rt_cxx_emit_call(size, expressions)
        args = (["&gen"] + rt_cxx_args(expressions)).join(", ")
        if size.nil?
            "#{capitalized_name}::emit(#{args})"
        else
            "#{capitalized_name}::emit<OpcodeSize::#{size}, FakeEmitterGenerator, NoAssert>(#{args})"
        end
    end

    def rt_cxx_functions
        count = (@args || []).length
        raw = (0...count).map { |i| "a[#{i}]" }
        decode_checks = (@args || []).each_with_index.map do |arg, i|
            "        && operandMatches<#{RoundTrip::cxx_type(arg)}>(op.m_#{arg.name}, a[#{i}], size)"
        end
        decode_checks << "        && op.m_metadataID == metadataID" unless @metadata.empty?
        setters = (@args || []).each_with_index.map do |arg, i|
            type = RoundTrip::cxx_type(arg)
            # The fallback's target is saved, as Fits<BoundLabel>::check saves the value's: convert writes the saved target, which
            # is 0 for a label that was never checked (the setter does not check its fallback), where the Swift setter writes
            # the fallback's offset.
            fallback = type == "BoundLabel" ? "[&] { BoundLabel label(static_cast<int>(fallback)); label.saveTarget(); return label; }()" : "operandFromRaw<#{type}>(gen, fallback)"
            "    case #{i}:\n        op->set#{arg.capitalized_name}(operandFromRaw<#{type}>(gen, value), [&] { return #{fallback}; });\n        break;"
        end
        sample_args = (0...count).map { |i| "sampleRaw(OperandKind::#{rt_kinds[i]}, j + #{i})" } + ["0"]
        <<-EOF.chomp
// #{name}
static_assert(#{capitalized_name}::opcodeID == #{id}, "#{name}'s id is not its place in BytecodeList.rb");

[[maybe_unused]] static bool emit_#{rt_ident}(FakeEmitterGenerator& gen, const uint64_t* a, int size)
{
    UNUSED_PARAM(a);
    switch (size) {
    case 0:
        return #{rt_cxx_emit_call("Narrow", raw)};
    case 1:
        return #{rt_cxx_emit_call("Wide16", raw)};
    case 2:
        return #{rt_cxx_emit_call("Wide32", raw)};
    default:
        #{rt_cxx_emit_call(nil, raw)};
        return true;
    }
}

[[maybe_unused]] static bool decodeMatches_#{rt_ident}(const uint8_t* instruction, OpcodeSize size, const uint64_t* a, unsigned metadataID)
{
    UNUSED_PARAM(a);
    UNUSED_PARAM(size);
    UNUSED_PARAM(metadataID);
    auto op = #{capitalized_name}::decode(instruction);
    UNUSED_VARIABLE(op);
    return true
#{decode_checks.join("\n")};
}

[[maybe_unused]] static void set_#{rt_ident}(FakeEmitterGenerator& gen, uint8_t* instruction, unsigned operand, uint64_t value, uint64_t fallback)
{
    UNUSED_PARAM(gen);
    UNUSED_PARAM(value);
    UNUSED_PARAM(fallback);
    auto* op = std::bit_cast<#{capitalized_name}*>(instruction);
    UNUSED_VARIABLE(op);
    switch (operand) {
#{setters.join("\n")}
    default:
        RELEASE_ASSERT_NOT_REACHED();
    }
}

[[maybe_unused]] static void sequence_#{rt_ident}(FakeEmitterGenerator& gen, unsigned j)
{
    UNUSED_PARAM(j);
    uint64_t a[] = { #{sample_args.join(", ")} };
    UNUSED_VARIABLE(a);
    #{rt_cxx_emit_call(nil, raw)};
}

[[maybe_unused]] static void bench_#{rt_ident}(FakeEmitterGenerator& gen)
{
    #{rt_cxx_emit_call(nil, RoundTrip::base_operands(self, "ull"))};
}
EOF
    end

    def rt_swift_construct(arg, expression)
        type = Swift::operand_type(arg.instance_variable_get(:@type)).sub("Sink.Label", "Int")
        "#{type}(roundTripRaw: #{expression}, position: position)"
    end

    def rt_swift_emit_call(sink, context, expressions, size)
        args = (@args || []).each_with_index.map { |arg, i| "#{arg.swift_name}: #{rt_swift_construct(arg, expressions[i])}" }
        args = ["into: &#{sink}", "context: &#{context}"] + args
        args << "size: #{size}" if size
        "#{capitalized_name}.emit(#{args.join(", ")})"
    end

    def rt_swift_cases
        count = (@args || []).length
        raw = (0...count).map { |i| "a#{i}" }
        emit_smallest = "        case #{id}:\n            #{rt_swift_emit_call("sink", "context", raw, nil)}"
        emit_sized = "        case #{id}:\n            _ = #{rt_swift_emit_call("sink", "context", raw, "size")}"
        setters = (@args || []).each_with_index.map do |arg, i|
            type = Swift::operand_type(arg.instance_variable_get(:@type), for_setter: true)
            construct = ->(e) { arg.swift_is_label? ? "Int32(truncatingIfNeeded: #{e})" : "#{type}(roundTripRaw: #{e}, position: 0)" }
            "            case #{i}:\n                #{capitalized_name}.set#{arg.capitalized_name}(#{construct.("value")}, inInstructionAt: at, of: &sink, context: &context, orElse: { #{construct.("fallback")} })"
        end
        set = "        case #{id}:\n            switch operand {\n#{setters.join("\n")}\n            default:\n                break\n            }"
        [emit_smallest, emit_sized, set, rt_swift_decode_case]
    end

    # The decoder: the operands it reads back from the instruction in the sink, emitted again at the same size into
    # an empty sink, must give the same bytes.
    def rt_swift_decode_case
        return "        case #{id}:\n            return true // a size prefix is not read back as an instruction" if swift_is_size_prefix?
        args = (@args || []).map do |arg|
            value = "operands.#{arg.swift_name}"
            "#{arg.swift_name}: #{arg.swift_is_label? ? ".offset(#{value})" : value}"
        end
        args = ["into: &copy", "context: &copyContext"] + args + ["size: size"]
        lines = ["        case #{id}:"]
        operands = (@args || []).empty? && @metadata.empty? ? "_" : "let operands"
        lines << "            #{operands} = #{capitalized_name}.decode(at: 0, of: &sink, context: &context)"
        lines << "            var copy = BufferSink()"
        lines << "            var copyContext = BufferSink.Context()"
        lines << "            copy.nextMetadataID = operands.metadataID" unless @metadata.empty?
        lines << "            _ = #{capitalized_name}.emit(#{args.join(", ")})"
        lines << "            return copy.bytes == sink.bytes"
        lines.join("\n")
    end

    def rt_swift_bench
        "        #{rt_swift_emit_call("writer", "context", RoundTrip::base_operands(self, ""), nil)}"
    end

    def rt_swift_sequence(j)
        "        position = sink.instructionPosition(in: &context)\n        #{rt_swift_emit_call("sink", "context", RoundTrip::sequence_operands(self, j, ""), nil)}"
    end
end

module DSL
    def self.write_round_trip_cases(bytecode_list, filename, mix_filename)
        opcodes = RoundTrip::opcodes(bytecode_list)
        mix = RoundTrip::read_mix(mix_filename, opcodes)
        kinds = RoundTrip::SAMPLES.keys
        max_operands = opcodes.map { |opcode| (opcode.args || []).length }.max
        GeneratedFile::create(filename, bytecode_list) do |template|
            template.body = <<-EOF
// Included inside namespace JSC of BytecodeEmitterRoundTripTest.cpp, after FakeEmitterGenerator, EmitterCase,
// EmitterMixEntry, SwiftEmitters, operandFromRaw, operandMatches and sampleRaw.

enum class OperandKind : uint8_t {
#{kinds.map { |kind| "    #{kind}," }.join("\n")}
};

#{kinds.map { |kind| "static constexpr uint64_t s_samples#{kind}[] = { #{RoundTrip::SAMPLES[kind].map { |v| "0x#{v.to_s(16)}ull" }.join(", ")} };" }.join("\n")}

static std::span<const uint64_t> samplesFor(OperandKind kind)
{
    switch (kind) {
#{kinds.map { |kind| "    case OperandKind::#{kind}:\n        return std::span { s_samples#{kind} };" }.join("\n")}
    }
    RELEASE_ASSERT_NOT_REACHED();
}

#{opcodes.map(&:rt_cxx_functions).join("\n\n")}

#{opcodes.map { |opcode| "static constexpr OperandKind s_kinds_#{opcode.rt_ident}[] = { #{(opcode.rt_kinds.map { |k| "OperandKind::#{k}" } + ["OperandKind::Bool"]).join(", ")} };" }.join("\n")}

static const EmitterCase s_emitterCases[] = {
#{opcodes.map { |opcode| "    { \"#{opcode.name}\", #{opcode.id}, #{(opcode.args || []).length}, s_kinds_#{opcode.rt_ident}, #{!opcode.metadata.empty?}, #{!opcode.checkpoints.nil?}, emit_#{opcode.rt_ident}, decodeMatches_#{opcode.rt_ident}, set_#{opcode.rt_ident} }," }.join("\n")}
};

static constexpr unsigned s_maxOperands = #{max_operands};

static void swiftEmitSmallest(SwiftEmitters& swift, unsigned opcodeID, const uint64_t* a)
{
    swift.emitSmallest(opcodeID, #{(0...max_operands).map { |i| "a[#{i}]" }.join(", ")});
}

static void swiftEmitSized(SwiftEmitters& swift, unsigned opcodeID, unsigned sizeIndex, const uint64_t* a)
{
    swift.emitSized(opcodeID, sizeIndex, #{(0...max_operands).map { |i| "a[#{i}]" }.join(", ")});
}

// The opcodes of the fixed sequence and the benchmark's mix, with their counts.
static const EmitterMixEntry s_emitterMix[] = {
#{mix.map { |opcode, count| "    { #{opcode.id}, #{count}, bench_#{opcode.rt_ident}, sequence_#{opcode.rt_ident} }," }.join("\n")}
};
EOF
        end
    end

    def self.write_round_trip_driver(bytecode_list, filename, mix_filename)
        opcodes = RoundTrip::opcodes(bytecode_list)
        mix = RoundTrip::read_mix(mix_filename, opcodes)
        max_operands = opcodes.map { |opcode| (opcode.args || []).length }.max
        params = (0...max_operands).map { |i| "_ a#{i}: UInt64" }
        cases = opcodes.map(&:rt_swift_cases)
        GeneratedFile::create(filename, bytecode_list) do |template|
            template.body = <<-EOF
internal import JSCSwiftBoundary

// What a driver sends the emitters: at most #{max_operands} operands, each raw (see RoundTripOperand); the unused are 0.
extension EmitterRoundTrip {
    @_expose(Cxx)
    mutating func emitSmallest(_ opcodeID: UInt32, #{params.join(", ")}) {
        let position = sink.instructionPosition(in: &context)
        switch opcodeID {
#{cases.map { |c| c[0] }.join("\n")}
        default:
            preconditionFailure("not an opcode")
        }
    }

    // Only for a size the instruction fits.
    @_expose(Cxx)
    mutating func emitSized(_ opcodeID: UInt32, _ sizeIndex: UInt32, #{params.join(", ")}) {
        let position = sink.instructionPosition(in: &context)
        let size: OpcodeSize = sizeIndex == 0 ? .narrow : sizeIndex == 1 ? .wide16 : .wide32
        switch opcodeID {
#{cases.map { |c| c[1] }.join("\n")}
        default:
            preconditionFailure("not an opcode")
        }
    }

    @_expose(Cxx)
    mutating func setOperand(_ opcodeID: UInt32, _ operand: UInt32, _ offset: UInt32, _ value: UInt64, _ fallback: UInt64) {
        let at = Int(offset)
        switch opcodeID {
#{cases.map { |c| c[2] }.join("\n")}
        default:
            preconditionFailure("not an opcode")
        }
    }

    // Whether the decoder reads back the one instruction the sink holds (see rt_swift_decode_case).
    @_expose(Cxx)
    mutating func decodeMatches(_ opcodeID: UInt32) -> Bool {
        let size = OpcodeSize(ofInstructionStartingWith: sink.bytes[0])
        switch opcodeID {
#{cases.map { |c| c[3] }.join("\n")}
        default:
            preconditionFailure("not an opcode")
        }
    }

    // The fixed sequence: the opcodes of the mix, once each, with the samples in turn, through the same emitters.
    @_expose(Cxx)
    mutating func emitSequence() {
        var position = sink.instructionPosition(in: &context)
#{mix.each_with_index.map { |(opcode, _), j| opcode.rt_swift_sequence(j) }.join("\n")}
        _ = position
    }
}

// The benchmark's mix, through the emitters into the sink `writer`: each opcode of the mix `count` times, with the
// first sample of every operand.
func emitBenchMix<Sink: BytecodeInstructionSink & ~Copyable>(into writer: inout Sink, context: inout Sink.Context) where Sink.Label == Int {
    let position = writer.instructionPosition(in: &context)
    _ = position
#{mix.map { |opcode, count| "    for _ in 0..<#{count} {\n#{opcode.rt_swift_bench}\n    }" }.join("\n")}
}
EOF
        end
    end
end
