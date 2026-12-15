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

#include "BytecodeEmitterFakeContext.h"
#include "BytecodeStructs.h"
#include "Fits.h"
#include "Label.h"

namespace JSC {

// The generator the emitters (OpX::emit) write into in the emitter round-trip test and benchmark: BytecodeGenerator's
// members they call, over the context's real instruction stream writer.
class FakeEmitterGenerator : public FakeEmitterContext {
public:
    void reset(unsigned firstMetadataID)
    {
        FakeEmitterContext::reset(firstMetadataID);
        m_forwardLabel = nullptr;
    }

    // The label a not yet placed jump of the test refers to, which records the jumps to it (a Label owned by the test).
    void setForwardLabel(Label* label) { m_forwardLabel = label; }
    Label* forwardLabel() const { return m_forwardLabel; }

    template<OpcodeSize size, typename... Ops>
    void writeOpcode(OpcodeID opcodeID, Ops... ops)
    {
        constexpr auto opcodeIDSize = OpcodeIDWidthBySize<JSOpcodeTraits, size>::opcodeIDSize;
        if constexpr (size == OpcodeSize::Wide16) {
            m_writer.write(
                Fits<OpcodeID, OpcodeSize::Narrow>::convert(op_wide16),
                Fits<OpcodeID, opcodeIDSize>::convert(opcodeID),
                Fits<Ops, size>::convert(ops)...);
        } else if constexpr (size == OpcodeSize::Wide32) {
            m_writer.write(
                Fits<OpcodeID, OpcodeSize::Narrow>::convert(op_wide32),
                Fits<OpcodeID, opcodeIDSize>::convert(opcodeID),
                Fits<Ops, size>::convert(ops)...);
        } else {
            m_writer.write(
                Fits<OpcodeID, opcodeIDSize>::convert(opcodeID),
                Fits<Ops, size>::convert(ops)...);
        }
    }

private:
    Label* m_forwardLabel { nullptr };
};

} // namespace JSC
