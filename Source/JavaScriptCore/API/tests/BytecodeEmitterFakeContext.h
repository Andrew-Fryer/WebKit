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

#pragma once

#include "Bytecodes.h"
#include "InstructionStream.h"
#include <limits>
#include <span>
#include <wtf/StdLibExtras.h>

namespace JSC {

// What the Swift of the emitter round-trip test imports of the fake generator: the state and the members of the sink ->
// context contract the Swift emitters' sink calls (append, patch, position, instructionByte, addMetadata). Apart
// from FakeEmitterGenerator, which adds what OpX::emit calls, because BytecodeStructs.h and Fits.h are not installed
// headers and a module of the test's own cannot reach them.
class FakeEmitterContext {
public:
    void reset(unsigned firstMetadataID)
    {
        m_writer.seek(0);
        m_nextMetadataID = firstMetadataID;
        m_lastOpcodeID = std::numeric_limits<unsigned>::max();
        m_usesCheckpoints = false;
        m_unresolvedJumpCount = 0;
    }

    // What the emitters call.
    void recordOpcode(OpcodeID opcodeID) { m_lastOpcodeID = opcodeID; }
    unsigned addMetadataFor(OpcodeID) { return m_nextMetadataID++; }
    void setUsesCheckpoints() { m_usesCheckpoints = true; }

    // The sink's contract with the context.
    void append(NOESCAPE std::span<const uint8_t> bytes)
    {
        unsigned start = m_writer.position();
        unsigned end = start + bytes.size();
        if (end > m_writer.m_instructions.size())
            m_writer.m_instructions.grow(end);
        memcpySpan(m_writer.m_instructions.mutableSpan().subspan(start, bytes.size()), bytes);
        m_writer.seek(end);
    }

    void patch(unsigned offset, NOESCAPE std::span<const uint8_t> bytes)
    {
        RELEASE_ASSERT(offset + bytes.size() <= m_writer.m_instructions.size());
        memcpySpan(m_writer.m_instructions.mutableSpan().subspan(offset, bytes.size()), bytes);
    }

    unsigned position() { return m_writer.position(); }
    uint8_t instructionByte(unsigned offset) const { return m_writer.m_instructions.span()[offset]; }
    unsigned addMetadata(unsigned) { return m_nextMetadataID++; }
    void recordOpcodeID(unsigned opcodeID) { m_lastOpcodeID = opcodeID; }
    void noteUnresolvedJump(unsigned, unsigned) { ++m_unresolvedJumpCount; }

    // What the test reads back.
    JSInstructionStreamWriter& writer() { return m_writer; }
    std::span<const uint8_t> bytes() { return m_writer.m_instructions.span().first(m_writer.position()); }
    unsigned lastOpcodeID() const { return m_lastOpcodeID; }
    bool usesCheckpoints() const { return m_usesCheckpoints; }
    unsigned nextMetadataID() const { return m_nextMetadataID; }
    unsigned unresolvedJumpCount() const { return m_unresolvedJumpCount; }

protected:
    JSInstructionStreamWriter m_writer;
    unsigned m_nextMetadataID { 0 };
    unsigned m_lastOpcodeID { std::numeric_limits<unsigned>::max() };
    bool m_usesCheckpoints { false };
    unsigned m_unresolvedJumpCount { 0 };
};

// The append in production's form (BytecodeGeneratorContext.h's bytecodeGeneratorAppend): an ALWAYS_INLINE free function over a
// std::span, which Swift sees as a function taking a Span (SafeInteropWrappers). The benchmark's second sink calls it.
ALWAYS_INLINE void fakeEmitterAppend(FakeEmitterContext& context, std::span<const uint8_t> bytes NOESCAPE)
{
    auto& writer = context.writer();
    size_t position = writer.position();
    if (position + bytes.size() > writer.m_instructions.size())
        writer.m_instructions.grow(position + bytes.size());
    memcpySpan(writer.m_instructions.mutableSpan().subspan(position, bytes.size()), bytes);
    writer.seek(position + bytes.size());
}

} // namespace JSC
