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

# The Swift emitters: for each opcode of a section emitted in BytecodeStructs.h, the Swift equivalent of its
# struct's emit functions, operand setters and decoder, written against BytecodeInstructionSink
# (bytecompiler/BytecodeInstructionSink.swift). Each takes the sink and the sink's context `inout`: the context is
# the C++ object that holds the instruction stream, which Swift cannot store, so it is passed to every call.

module Swift
    # Swift's reserved words, which an operand name must escape with backquotes.
    KEYWORDS = %w[
        as associatedtype break case catch class continue default defer deinit do else enum extension fallthrough
        false fileprivate for func guard if import in init inout internal is let nil open operator private
        protocol public repeat rethrows return self static struct subscript super switch throw throws true try
        typealias var where while
    ]

    INTEGER_TYPES = {
        "bool" => "Bool",
        "int" => "Int32",
        "unsigned" => "UInt32",
        "uint8_t" => "UInt8",
        "uintptr_t" => "UInt",
    }

    def self.identifier(name)
        KEYWORDS.include?(name) ? "`#{name}`" : name
    end

    # The Swift type of an operand of C++ type `type`. A jump target is a BoundLabel over the sink's labels when
    # emitted, and the relative target (the int Fits<BoundLabel> converts) when set in place.
    def self.operand_type(type, for_setter: false)
        name = type.to_s
        return (for_setter ? "Int32" : "BoundLabel<Sink.Label>") if name == "BoundLabel"
        INTEGER_TYPES[name] || "JSC.#{name}"
    end

    # op_wide16 -> wide16, op_get_by_id -> getById, op_jmp -> jmp.
    def self.case_name(opcode)
        words = opcode.unprefixed_name.to_s.sub(/\Aop_/, "").split("_")
        identifier(([words.first] + words.drop(1).map(&:capitalize)).join)
    end

    def self.size_offset(size)
        size == :narrow ? 1 : 2
    end

    def self.size_width(size)
        { narrow: 1, wide16: 2, wide32: 4 }[size]
    end
end

class Argument
    def swift_name
        Swift::identifier(@name.to_s)
    end

    def swift_param(for_setter: false)
        "#{swift_name}: #{Swift::operand_type(@type, for_setter: for_setter)}"
    end

    def swift_is_label?
        @type.to_s == "BoundLabel"
    end

    # The value whose encoding is written: a label is written as its target relative to the instruction.
    def swift_operand
        swift_is_label? ? "#{@name}Target" : swift_name
    end
end

class Opcode
    def swift_case(id)
        "    case #{Swift::case_name(self)} = #{id}"
    end

    # op_wide16 and op_wide32 prefix an instruction: they are emitted, never read back as one.
    def swift_is_size_prefix?
        [wide16, wide32].map(&:to_s).include?(name)
    end

    def swift_has_metadata?
        !@metadata.empty?
    end

    def swift_args
        @args || []
    end

    def swift_params(for_setter: false)
        swift_args.map { |arg| arg.swift_param(for_setter: for_setter) }
    end

    def swift_param_list
        (["into sink: inout Sink", "context: inout Sink.Context"] + swift_params).join(", ")
    end

    def swift_forwarded_args
        (["into: &sink", "context: &context"] + swift_args.map { |arg| "#{arg.name}: #{arg.swift_name}" }).join(", ")
    end

    def swift_operands
        operands = swift_args.map(&:swift_operand)
        operands << "metadataID" if swift_has_metadata?
        operands
    end

    def swift_label_args
        swift_args.select(&:swift_is_label?)
    end

    def swift_encode_case(size)
        width = Swift::size_width(size)
        prefix = size == :narrow ? [] : ["OpcodeID.#{size}.rawValue"]
        count = prefix.length + 1 + swift_operands.length * width
        lines = ["        case .#{size}:"]
        lines << "            var bytes = InlineArray<#{count}, UInt8>(repeating: 0)"
        prefix.each_with_index { |byte, index| lines << "            bytes[#{index}] = #{byte}" }
        lines << "            bytes[#{prefix.length}] = opcodeID.rawValue"
        swift_operands.each_with_index do |operand, index|
            lines << "            bytes.storeOperand(#{operand}, at: #{prefix.length + 1 + index * width}, size: .#{size})"
        end
        lines << "            sink.appendInstruction(bytes.span, to: &context)"
        lines.join("\n")
    end

    def swift_has_labels?
        !swift_label_args.empty?
    end

    def swift_encoder_params
        params = swift_param_list
        params += ", metadataID: UInt32" if swift_has_metadata?
        params
    end

    # What every encoding runs before its bytes, in this order, with `size` the OpcodeSize expression: the
    # checkpoints flag, the jump targets, the fits checks, then the opcode and the forward jumps recorded.
    def swift_encode_prologue(size)
        checks = swift_operands.map { |operand| "#{operand}.fits(in: #{size})" }
        label_targets = swift_label_args.map do |arg|
            "        let #{arg.swift_operand} = #{arg.swift_name}.relativeTarget(from: position)"
        end
        forward_jumps = swift_label_args.map do |arg|
            "        sink.addUnresolvedJump(from: #{arg.swift_name}, at: position, opcodeID: opcodeID, size: #{size}, in: &context)"
        end
        lines = []
        lines << "        sink.setUsesCheckpoints(in: &context)" unless @checkpoints.nil?
        lines << "        let position = sink.instructionPosition(in: &context)" unless label_targets.empty?
        lines += label_targets
        if checks.empty?
            lines << "        sink.recordOpcode(opcodeID, size: #{size}, in: &context)"
        else
            lines << "        guard #{checks.join(",\n            ")} else {"
            lines << "            return false"
            lines << "        }"
            lines << "        sink.recordOpcode(opcodeID, size: #{size}, in: &context)"
        end
        lines + forward_jumps
    end

    # A jump's encoder in every size. Out of line: the default emit inlines only the narrow encoding, and comes
    # here for wide16 and wide32, which few jumps need.
    def swift_encoder
        lines = []
        lines << "    @inline(never)" if swift_has_labels?
        lines << "    private static func encode<Sink: BytecodeInstructionSink & ~Copyable>(#{swift_encoder_params}, size: OpcodeSize) -> Bool {"
        lines += swift_encode_prologue("size")
        lines << "        switch size {"
        lines += [:narrow, :wide16, :wide32].map { |size| swift_encode_case(size) }
        lines << "        }"
        lines << "        return true"
        lines << "    }"
        lines.join("\n")
    end

    # A jump's narrow encoding alone, no size switch: what the default emit runs inline for nearly every jump.
    def swift_narrow_encoder
        lines = []
        lines << "    // Always inlined: its one caller is the default emit above, whose first try it is."
        lines << "    @inline(__always)"
        lines << "    private static func encodeNarrow<Sink: BytecodeInstructionSink & ~Copyable>(#{swift_encoder_params}) -> Bool {"
        lines += swift_encode_prologue(".narrow")
        lines += swift_encode_case(:narrow).lines.drop(1).map { |line| line.chomp.sub(/\A    /, "") }
        lines << "        return true"
        lines << "    }"
        lines.join("\n")
    end

    def swift_metadata_local
        swift_has_metadata? ? "        let metadataID = sink.addMetadata(for: opcodeID, in: &context)\n" : ""
    end

    def swift_encode_args
        args = swift_forwarded_args
        args += ", metadataID: metadataID" if swift_has_metadata?
        args
    end

    def swift_encode_call(size)
        "encode(#{swift_encode_args}, size: #{size})"
    end

    # The default emit's first try: a jump's narrow encoder, the generic encoder otherwise.
    def swift_first_encode_call
        swift_has_labels? ? "encodeNarrow(#{swift_encode_args})" : swift_encode_call(".narrow")
    end

    def swift_emitters
        <<-EOF.chomp
    static func emit<Sink: BytecodeInstructionSink & ~Copyable>(#{swift_param_list}) {
#{swift_metadata_local}        if #{swift_first_encode_call} {
            return
        }
        if #{swift_encode_call(".wide16")} {
            return
        }
        let didEmit = #{swift_encode_call(".wide32")}
        assert(didEmit)
    }

    @discardableResult
    static func emit<Sink: BytecodeInstructionSink & ~Copyable>(#{swift_param_list}, size: OpcodeSize) -> Bool {
#{swift_metadata_local}        let didEmit = #{swift_encode_call("size")}
        assert(didEmit)
        return didEmit
    }
EOF
    end

    def swift_setters
        swift_args.map do |arg|
            type = Swift::operand_type(arg.instance_variable_get(:@type), for_setter: true)
            setter = <<-EOF.chomp
    static func set#{arg.capitalized_name}<Sink: BytecodeInstructionSink & ~Copyable>(_ value: #{type}, inInstructionAt offset: Int, of sink: inout Sink, context: inout Sink.Context, orElse fallback: () -> #{type}) {
        sink.setOperand(value, index: #{arg.index}, ofInstruction: opcodeID, at: offset, in: &context, orElse: fallback)
    }
EOF
            next setter unless arg.swift_is_label?
            # A jump's target, patched when its label is placed: the label pool recorded the size the jump was emitted in.
            setter + "\n\n" + <<-EOF.chomp
    static func set#{arg.capitalized_name}<Sink: BytecodeInstructionSink & ~Copyable>(_ value: #{type}, inInstructionAt offset: Int, size: OpcodeSize, of sink: inout Sink, context: inout Sink.Context, orElse fallback: () -> #{type}) {
        assert(sink.instructionSize(at: offset, ofInstruction: opcodeID, in: &context) == size)
        sink.setOperand(value, index: #{arg.index}, ofInstructionAt: offset, size: size, in: &context, orElse: fallback)
    }
EOF
        end
    end

    # The operands read back from an instruction, as the struct's decode in BytecodeStructs.h reads them: a jump
    # target as its target relative to the instruction, then the metadata id.
    def swift_decoder
        # [the field, its argument label (a keyword needs no backquotes there), its type]
        fields = swift_args.map { |arg| [arg.swift_name, arg.name.to_s, Swift::operand_type(arg.instance_variable_get(:@type), for_setter: true)] }
        fields << ["metadataID", "metadataID", "UInt32"] if swift_has_metadata?
        struct_lines = fields.map { |name, _, type| "        var #{name}: #{type}" }
        reads = fields.each_with_index.map do |(_, label, _), index|
            "            #{label}: sink.operand(#{index}, ofInstructionAt: offset, size: size, in: &context)"
        end
        decoded = fields.empty? ? "        return Operands()" : "        return Operands(\n#{reads.join(",\n")}\n        )"
        <<-EOF.chomp
    struct Operands {
#{struct_lines.join("\n")}
    }

    static func decode<Sink: BytecodeInstructionSink & ~Copyable>(at offset: Int, of sink: inout Sink, context: inout Sink.Context) -> Operands {
        decode(at: offset, size: sink.instructionSize(at: offset, ofInstruction: opcodeID, in: &context), of: &sink, context: &context)
    }

    // The operands of the instruction at `offset`, emitted in `size`: a sink that recorded the size reads no prefix.
    static func decode<Sink: BytecodeInstructionSink & ~Copyable>(at offset: Int, size: OpcodeSize, of sink: inout Sink, context: inout Sink.Context) -> Operands {
        assert(sink.instructionSize(at: offset, ofInstruction: opcodeID, in: &context) == size)
#{decoded}
    }
EOF
    end

    def swift_struct
        <<-EOF.chomp
enum #{capitalized_name} {
    static let opcodeID = OpcodeID.#{Swift::case_name(self)}
    static let length = #{length}

#{([swift_emitters] + swift_setters + (swift_is_size_prefix? ? [] : [swift_decoder]) + (swift_has_labels? ? [swift_narrow_encoder] : []) + [swift_encoder]).join("\n\n")}
}
EOF
    end
end

module DSL
    def self.write_swift_emitters(bytecode_list, filename)
        opcodes = opcodes_filter { |s| s.config[:emit_in_structs_file] && !s.is_wasm? }
        opcodes.each_with_index do |opcode, index|
            # Every operand encoding writes the opcode as one byte, as JSOpcodeTraits::maxOpcodeIDWidth says.
            raise "#{opcode.name} does not fit a one-byte opcode" if index > 255
            raise "#{opcode.name} is out of order" if opcode.id != index
        end

        GeneratedFile::create(filename, bytecode_list) do |template|
            template.body = <<-EOF
internal import JSCSwiftBoundary

// The values of JSC::OpcodeID in Bytecodes.h.
enum OpcodeID: UInt8 {
#{opcodes.map.with_index { |opcode, index| opcode.swift_case(index) }.join("\n")}
}

extension OpcodeID {
    // Bytecodes.h's opcodeLengths: an instruction's operands, its metadata ID included.
    var length: Int {
        switch self {
#{opcodes.map { |opcode| "        case .#{Swift::case_name(opcode)}: #{opcode.length}" }.join("\n")}
        }
    }
}

#{opcodes.map(&:swift_struct).join("\n\n")}
EOF
        end
    end
end
