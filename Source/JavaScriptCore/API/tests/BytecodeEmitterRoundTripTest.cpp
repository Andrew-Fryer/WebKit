/*
 * Copyright (C) 2026 Apple Inc. All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 * 1. Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in the
 *    documentation and/or other materials provided with the distribution.
 *
 * THIS SOFTWARE IS PROVIDED BY APPLE INC. AND ITS CONTRIBUTORS ``AS IS''
 * AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO,
 * THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR
 * PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL APPLE INC. OR ITS CONTRIBUTORS
 * BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
 * CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
 * SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
 * INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
 * CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
 * ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF
 * THE POSSIBILITY OF SUCH DAMAGE.
 */

#include "config.h"
#include "BytecodeEmitterFakeGenerator.h"
#include "BytecodeEmitterRoundTrip.h"
#include "JSCEmitterRoundTripSwift-Swift.h"
#include <stdio.h>
#include <string>
#include <string_view>
#include <type_traits>

WTF_ALLOW_UNSAFE_BUFFER_USAGE_BEGIN

namespace JSC {
namespace {

using SwiftEmitters = JSCEmitterRoundTripSwift::EmitterRoundTrip;

// A raw operand is a UInt64 both languages turn into the operand type: see generator/RoundTrip.rb for its meaning per
// type. The generated cases are written against these functions.

template<typename T>
inline constexpr bool dependentFalse = false;

template<typename T>
T scalarFromRaw(uint64_t raw)
{
    if constexpr (std::is_same_v<T, bool>)
        return !!raw;
    else if constexpr (std::is_integral_v<T> || std::is_enum_v<T>)
        return static_cast<T>(raw);
    else if constexpr (std::is_same_v<T, VirtualRegister>)
        return VirtualRegister(static_cast<int32_t>(static_cast<uint32_t>(raw)));
    else if constexpr (std::is_same_v<T, OperandTypes>)
        return OperandTypes(ResultType(static_cast<uint8_t>(raw & 0xff)), ResultType(static_cast<uint8_t>((raw >> 8) & 0xff)));
    else if constexpr (std::is_same_v<T, ResultType>)
        return ResultType(static_cast<uint8_t>(raw));
    else if constexpr (std::is_same_v<T, ECMAMode>)
        return ECMAMode::fromByte(static_cast<uint8_t>(raw));
    else if constexpr (std::is_same_v<T, PrivateFieldPutKind>)
        return PrivateFieldPutKind::fromByte(static_cast<uint8_t>(raw));
    else if constexpr (std::is_same_v<T, PutByIdFlags>) {
        auto mode = raw & 2 ? ECMAMode::strict() : ECMAMode::sloppy();
        return raw & 1 ? PutByIdFlags::createDirect(mode) : PutByIdFlags::create(mode);
    } else if constexpr (std::is_same_v<T, SymbolTableOrScopeDepth>)
        return SymbolTableOrScopeDepth::raw(static_cast<uint32_t>(raw));
    else if constexpr (std::is_same_v<T, GetPutInfo>) {
        auto mode = ((raw >> 24) & 0xff) ? ECMAMode::strict() : ECMAMode::sloppy();
        return GetPutInfo(static_cast<ResolveMode>((raw >> 16) & 0xff), static_cast<ResolveType>(raw & 0xff), static_cast<InitializationMode>((raw >> 8) & 0xff), mode);
    } else
        static_assert(dependentFalse<T>, "an operand type the round trip has no raw value for");
}

// A label's kind is in bits 32 and 33: 0 a target relative to the jump, 1 a label already placed (at the jump plus the
// offset in the low bits), 2 a label not yet placed.
template<typename T>
T operandFromRaw(FakeEmitterGenerator& gen, uint64_t raw)
{
    if constexpr (std::is_same_v<T, BoundLabel>) {
        int delta = static_cast<int32_t>(static_cast<uint32_t>(raw));
        switch ((raw >> 32) & 3) {
        case 0:
            return BoundLabel(delta);
        case 1:
            return BoundLabel(&gen.writer(), static_cast<int>(gen.position()) + delta);
        default:
            return BoundLabel(&gen.writer(), gen.forwardLabel());
        }
    } else
        return scalarFromRaw<T>(raw);
}

template<typename T>
uint64_t rawOf(const T& value)
{
    if constexpr (std::is_same_v<T, bool>)
        return value;
    else if constexpr (std::is_enum_v<T>)
        return static_cast<uint32_t>(static_cast<std::underlying_type_t<T>>(value));
    else if constexpr (std::is_integral_v<T>)
        return static_cast<uint32_t>(value);
    else if constexpr (std::is_same_v<T, VirtualRegister>)
        return static_cast<uint32_t>(value.offset());
    else if constexpr (std::is_same_v<T, OperandTypes>)
        return static_cast<uint64_t>(value.first().bits()) | static_cast<uint64_t>(value.second().bits()) << 8;
    else if constexpr (std::is_same_v<T, ResultType>)
        return value.bits();
    else if constexpr (std::is_same_v<T, ECMAMode> || std::is_same_v<T, PrivateFieldPutKind>)
        return value.value();
    else if constexpr (std::is_same_v<T, PutByIdFlags>)
        return (value.ecmaMode().isStrict() ? 2 : 0) | (value.isDirect() ? 1 : 0);
    else if constexpr (std::is_same_v<T, SymbolTableOrScopeDepth>)
        return value.raw();
    else if constexpr (std::is_same_v<T, GetPutInfo>)
        return value.operand();
    else
        static_assert(dependentFalse<T>, "an operand type the round trip cannot read back");
}

// Whether the operand a decoder read is the one emitted. A label reads back as its relative target, which is the
// offset in the raw operand, or 0 for a label not yet placed. A narrow OperandTypes writes the unknown type as 0, and
// reads 0 as the unknown type.
template<typename T>
bool operandMatches(T decoded, uint64_t raw, OpcodeSize size)
{
    if constexpr (std::is_same_v<T, BoundLabel>) {
        int expected = ((raw >> 32) & 3) == 2 ? 0 : static_cast<int32_t>(static_cast<uint32_t>(raw));
        return static_cast<int>(decoded) == expected;
    } else if constexpr (std::is_same_v<T, OperandTypes>) {
        auto expectedType = [&](uint8_t bits) -> uint8_t {
            return size == OpcodeSize::Narrow && !bits ? ResultType::unknownType().bits() : bits;
        };
        return decoded.first().bits() == expectedType(raw & 0xff) && decoded.second().bits() == expectedType((raw >> 8) & 0xff);
    } else if constexpr (std::is_integral_v<T> && std::is_signed_v<T> && sizeof(T) == 4) {
        // The generated C++ decoder passes the operand's stored bytes to Fits<int>::convert as unsigned, so a negative
        // int operand decodes zero-extended from a narrow or wide16 instruction (the Swift decoder sign-extends it).
        uint32_t expected = static_cast<uint32_t>(raw);
        if (size == OpcodeSize::Narrow)
            expected &= 0xff;
        else if (size == OpcodeSize::Wide16)
            expected &= 0xffff;
        return static_cast<uint32_t>(decoded) == expected;
    } else
        return rawOf(decoded) == rawOf(scalarFromRaw<T>(raw));
}

struct EmitterCase;
struct EmitterMixEntry;
enum class OperandKind : uint8_t;

uint64_t sampleRaw(OperandKind, unsigned index);

struct EmitterCase {
    const char* name;
    unsigned opcodeID;
    unsigned operandCount;
    const OperandKind* kinds;
    bool hasMetadata;
    bool usesCheckpoints;
    // The C++ emitter at size -1 (the smallest), 0, 1, 2 (narrow, wide16, wide32); false when the instruction does not fit.
    bool (*emit)(FakeEmitterGenerator&, const uint64_t*, int);
    // Whether OpX::decode reads back the operands (and the metadata id) emitted, at the size of the instruction.
    bool (*decodeMatches)(const uint8_t*, OpcodeSize, const uint64_t*, unsigned);
    void (*set)(FakeEmitterGenerator&, uint8_t*, unsigned, uint64_t, uint64_t);
};

struct EmitterMixEntry {
    unsigned opcodeID;
    unsigned count;
    void (*bench)(FakeEmitterGenerator&);
    void (*sequence)(FakeEmitterGenerator&, unsigned);
};

#include "BytecodeEmitterRoundTripCases.h" // NOLINT(build/include_order)

uint64_t sampleRaw(OperandKind kind, unsigned index)
{
    auto samples = samplesFor(kind);
    return samples[index % samples.size()];
}

struct Report {
    unsigned failures { 0 };
    unsigned emissions { 0 };
    unsigned rejectedSizes { 0 };
    unsigned decodes { 0 };
    unsigned setterCases { 0 };
    unsigned sequenceInstructions { 0 };
};

constexpr unsigned maxPrintedFailures = 40;

void appendHexByte(std::string& result, uint8_t byte)
{
    constexpr std::string_view digits = "0123456789abcdef";
    result += digits[byte >> 4];
    result += digits[byte & 0xf];
    result += ' ';
}

std::string hexOf(std::span<const uint8_t> bytes)
{
    std::string result;
    for (uint8_t byte : bytes)
        appendHexByte(result, byte);
    return result;
}

std::string hexOfSwift(const SwiftEmitters& swift)
{
    std::string result;
    for (unsigned i = 0; i < swift.byteCount(); ++i)
        appendHexByte(result, swift.byte(i));
    return result;
}

// The arguments are const char* (the case names, the hex dumps), which SAFE_FPRINTF rejects.
#define FAIL(report, ...) \
    do { \
        if (++(report).failures <= maxPrintedFailures) { \
            fprintf(stderr, "FAIL: "); /* NOLINT(safercpp/printf) */ \
            fprintf(stderr, __VA_ARGS__); /* NOLINT(safercpp/printf) */ \
            fprintf(stderr, "\n"); /* NOLINT(safercpp/printf) */ \
        } \
    } while (0)

bool sameBytes(FakeEmitterGenerator& gen, const SwiftEmitters& swift)
{
    auto cxxBytes = gen.bytes();
    if (cxxBytes.size() != swift.byteCount())
        return false;
    for (unsigned i = 0; i < cxxBytes.size(); ++i) {
        if (cxxBytes[i] != swift.byte(i))
            return false;
    }
    return true;
}

// What the two emitters leave besides the bytes: the last opcode, the checkpoint flag, the metadata ids taken and the
// jumps recorded on the label not yet placed (by the C++ in the Label, by the Swift in the sink).
bool sameState(FakeEmitterGenerator& gen, const Label& label, const SwiftEmitters& swift)
{
    if (gen.lastOpcodeID() != swift.lastOpcode() || gen.usesCheckpoints() != swift.usesCheckpoints() || gen.nextMetadataID() != swift.nextMetadataID())
        return false;
    auto& jumps = label.unresolvedJumps();
    if (jumps.size() != swift.unresolvedJumpCount())
        return false;
    for (unsigned i = 0; i < jumps.size(); ++i) {
        if (static_cast<unsigned>(jumps[i]) != swift.unresolvedJumpOffset(i))
            return false;
    }
    return true;
}

OpcodeSize sizeOfInstruction(const uint8_t* instruction)
{
    if (*instruction == op_wide32)
        return OpcodeSize::Wide32;
    if (*instruction == op_wide16)
        return OpcodeSize::Wide16;
    return OpcodeSize::Narrow;
}

constexpr const char* sizeNames[] = { "smallest", "narrow", "wide16", "wide32" };

// One emission, at one size, of one set of operands: through OpX::emit and through the Swift emitter, then the same
// bytes, the same state and the decoder.
void compareEmission(Report& report, const EmitterCase& c, const uint64_t* operands, int size, unsigned firstMetadataID, SwiftEmitters& swift, unsigned variant)
{
    FakeEmitterGenerator gen;
    Label label;
    gen.reset(firstMetadataID);
    gen.setForwardLabel(&label);
    bool didEmit = c.emit(gen, operands, size);
    if (!didEmit) {
        // The C++ rejects the size: it must have written nothing, and the smallest size is chosen without it.
        ++report.rejectedSizes;
        if (gen.position())
            FAIL(report, "%s variant %u %s: the C++ wrote %u bytes and said it did not fit", c.name, variant, sizeNames[size + 1], gen.position());
        return;
    }
    ++report.emissions;

    swift.reset(firstMetadataID);
    if (size < 0)
        swiftEmitSmallest(swift, c.opcodeID, operands);
    else
        swiftEmitSized(swift, c.opcodeID, size, operands);

    if (!sameBytes(gen, swift) || !sameState(gen, label, swift)) {
        FAIL(report, "%s variant %u %s metadata %u: C++ [%s] last %u checkpoints %d metadata %u jumps %zu, Swift [%s] last %u checkpoints %d metadata %u jumps %u",
            c.name, variant, sizeNames[size + 1], firstMetadataID, hexOf(gen.bytes()).c_str(), gen.lastOpcodeID(), gen.usesCheckpoints(), gen.nextMetadataID(), label.unresolvedJumps().size(),
            hexOfSwift(swift).c_str(), swift.lastOpcode(), swift.usesCheckpoints(), swift.nextMetadataID(), swift.unresolvedJumpCount());
        return;
    }
    if (size >= 0 && sizeOfInstruction(gen.bytes().data()) != (!size ? OpcodeSize::Narrow : size == 1 ? OpcodeSize::Wide16 : OpcodeSize::Wide32))
        FAIL(report, "%s variant %u: emitted at size %s, but not in it: [%s]", c.name, variant, sizeNames[size + 1], hexOf(gen.bytes()).c_str());
    if (c.usesCheckpoints != gen.usesCheckpoints())
        FAIL(report, "%s: checkpoints flag %d, the opcode has checkpoints: %d", c.name, gen.usesCheckpoints(), c.usesCheckpoints);

    // The decoder, on a copy placed so that the operands of a wide instruction are aligned for their type.
    alignas(8) uint8_t buffer[128] = { };
    auto bytes = gen.bytes();
    RELEASE_ASSERT(bytes.size() + 2 <= sizeof(buffer));
    memcpySpan(std::span { buffer }.subspan(2), bytes);
    ++report.decodes;
    if (!c.decodeMatches(buffer + 2, sizeOfInstruction(buffer + 2), operands, firstMetadataID))
        FAIL(report, "%s variant %u %s metadata %u: the decoder does not read back [%s]", c.name, variant, sizeNames[size + 1], firstMetadataID, hexOf(bytes).c_str());
    // The Swift decoder, on the same bytes in the Swift sink: emitted again from what it reads, at the same size.
    if (!swift.decodeMatches(c.opcodeID))
        FAIL(report, "%s variant %u %s metadata %u: the Swift decoder does not read back [%s]", c.name, variant, sizeNames[size + 1], firstMetadataID, hexOf(bytes).c_str());
}

constexpr unsigned metadataStarts[] = { 0, 255, 256, 65535, 65536 };

void testEmitters(Report& report, SwiftEmitters& swift)
{
    for (unsigned caseIndex = 0; caseIndex < std::size(s_emitterCases); ++caseIndex) {
        const auto& c = s_emitterCases[caseIndex];
        if (c.opcodeID != caseIndex)
            FAIL(report, "%s: id %u at place %u", c.name, c.opcodeID, caseIndex);
        // The prefixes are not instructions: they have no operands, and OpWide16::decode asserts on a stream that is not wide.
        if (c.opcodeID == op_wide16 || c.opcodeID == op_wide32)
            continue;

        uint64_t base[s_maxOperands] = { };
        for (unsigned i = 0; i < c.operandCount; ++i)
            base[i] = samplesFor(c.kinds[i])[0];

        unsigned variant = 0;
        auto run = [&](const uint64_t* operands, bool allMetadata) {
            for (unsigned metadata : metadataStarts) {
                if (metadata && !(allMetadata && c.hasMetadata))
                    break;
                for (int size = -1; size <= 2; ++size)
                    compareEmission(report, c, operands, size, metadata, swift, variant);
            }
            ++variant;
        };

        run(base, true);
        for (unsigned operand = 0; operand < c.operandCount; ++operand) {
            auto samples = samplesFor(c.kinds[operand]);
            for (unsigned s = 1; s < samples.size(); ++s) {
                uint64_t operands[s_maxOperands];
                memcpySpan(std::span { operands }, std::span { base });
                operands[operand] = samples[s];
                run(operands, false);
            }
        }
    }
}

// Every setter of every opcode at every size the base instruction fits: the C++ setter in place on a copy of the bytes,
// the Swift setter in its sink, with each value of the operand's type, whether it fits the size or not (the fallback
// is the operand's own sample, which fits the size the base instruction was emitted in: the C++ setter asserts that
// its fallback fits).
void testSetters(Report& report, SwiftEmitters& swift)
{
    for (const auto& c : s_emitterCases) {
        uint64_t base[s_maxOperands] = { };
        for (unsigned i = 0; i < c.operandCount; ++i)
            base[i] = samplesFor(c.kinds[i])[0];

        for (int size = 0; size <= 2; ++size) {
            FakeEmitterGenerator gen;
            Label label;
            gen.reset(0);
            gen.setForwardLabel(&label);
            if (!c.emit(gen, base, size))
                continue;
            auto emitted = gen.bytes();

            for (unsigned operand = 0; operand < c.operandCount; ++operand) {
                auto samples = samplesFor(c.kinds[operand]);
                uint64_t fallback = samples[0];
                for (uint64_t value : samples) {
                    alignas(8) uint8_t buffer[128] = { };
                    memcpySpan(std::span { buffer }.subspan(2), emitted);
                    FakeEmitterGenerator setterGen;
                    Label setterLabel;
                    setterGen.reset(0);
                    setterGen.setForwardLabel(&setterLabel);
                    c.set(setterGen, buffer + 2, operand, value, fallback);

                    swift.reset(0);
                    swiftEmitSized(swift, c.opcodeID, size, base);
                    swift.setOperand(c.opcodeID, operand, 0, value, fallback);

                    ++report.setterCases;
                    bool same = swift.byteCount() == emitted.size();
                    for (unsigned i = 0; same && i < emitted.size(); ++i)
                        same = swift.byte(i) == buffer[2 + i];
                    if (!same)
                        FAIL(report, "%s set operand %u (%s) to %llx (fallback %llx): C++ [%s] Swift [%s]", c.name, operand, sizeNames[size + 1], static_cast<unsigned long long>(value), static_cast<unsigned long long>(fallback), hexOf(std::span { buffer + 2, emitted.size() }).c_str(), hexOfSwift(swift).c_str());
                }
            }
        }
    }
}

// The fixed sequence: the opcodes of BytecodeEmitterBenchMix.txt once each, with the samples in turn.
void testSequence(Report& report, SwiftEmitters& swift)
{
    FakeEmitterGenerator gen;
    Label label;
    gen.reset(0);
    gen.setForwardLabel(&label);
    unsigned j = 0;
    for (const auto& entry : s_emitterMix)
        entry.sequence(gen, j++);
    report.sequenceInstructions = j;

    swift.reset(0);
    swift.emitSequence();
    if (!sameBytes(gen, swift) || !sameState(gen, label, swift))
        FAIL(report, "the fixed sequence of %u instructions differs: C++ %zu bytes, Swift %u bytes", j, gen.bytes().size(), swift.byteCount());

    // The benchmark's mix into the real writer: the Swift emitters through the writer as their sink, the C++ through
    // OpX::emit, the same bytes.
    FakeEmitterGenerator cxxMix;
    FakeEmitterGenerator swiftMix;
    for (const auto& entry : s_emitterMix) {
        for (unsigned i = 0; i < entry.count; ++i)
            entry.bench(cxxMix);
    }
    static_cast<void>(JSCEmitterRoundTripSwift::emitBenchMixSwift(swiftMix, 0)); // The bytes are compared below.
    auto a = cxxMix.bytes();
    auto b = swiftMix.bytes();
    if (!equalSpans(a, b))
        FAIL(report, "the benchmark's mix differs: C++ %zu bytes, Swift %zu bytes", a.size(), b.size());
}

} // namespace
} // namespace JSC

using namespace JSC;

extern "C" int testBytecodeEmitterRoundTrip()
{
    Report report;
    auto swift = SwiftEmitters::init();
    testEmitters(report, swift);
    testSetters(report, swift);
    testSequence(report, swift);
    SAFE_FPRINTF(stderr, "testBytecodeEmitterRoundTrip: %zu opcodes, %u emissions compared and decoded (%u sizes rejected by both), %u setter cases, a sequence of %u instructions: %u failure(s)\n",
        std::size(s_emitterCases), report.emissions, report.rejectedSizes, report.setterCases, report.sequenceInstructions, report.failures);
    return report.failures;
}

extern "C" int testBytecodeEmitterBench(const char* mode, unsigned rounds)
{
    std::string_view modeName { mode };
    bool useSwift = modeName == "swift";
    bool useSwiftProd = modeName == "swiftprod";
    bool useSwiftOwned = modeName == "swiftowned";
    if (!useSwift && !useSwiftProd && !useSwiftOwned && modeName != "cxx")
        return 1;
    unsigned perRound = 0;
    for (const auto& entry : s_emitterMix)
        perRound += entry.count;

    FakeEmitterGenerator gen;
    size_t bytes = 0;
    for (unsigned round = 0; round < rounds; ++round) {
        gen.reset(0);
        if (useSwift || useSwiftProd || useSwiftOwned) {
            bytes += JSCEmitterRoundTripSwift::emitBenchMixSwift(gen, useSwift ? 0 : useSwiftProd ? 1 : 2);
            continue;
        }
        for (const auto& entry : s_emitterMix) {
            for (unsigned i = 0; i < entry.count; ++i)
                entry.bench(gen);
        }
        bytes += gen.position();
    }
    fprintf(stderr, "testBytecodeEmitterBench %s: %u rounds of %u instructions (%u in all), %zu bytes\n", mode, rounds, perRound, rounds * perRound, bytes); // NOLINT(safercpp/printf): SAFE_FPRINTF rejects the const char* mode.
    return 0;
}

WTF_ALLOW_UNSAFE_BUFFER_USAGE_END
