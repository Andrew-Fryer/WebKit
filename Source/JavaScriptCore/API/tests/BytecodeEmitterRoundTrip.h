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

// The test's Swift module is built by the CMake developer build only; the Xcode testapi has neither it nor the test.
#if __has_include("JSCEmitterRoundTripSwift-Swift.h")
#define JSC_EMITTER_ROUND_TRIP_TEST 1
#else
#define JSC_EMITTER_ROUND_TRIP_TEST 0
#endif

#ifdef __cplusplus
extern "C" {
#endif

// The stage 1 gate of the bytecode compiler's port (the Swift emitters): every opcode, operand type, size and value on
// both sides of each Fits limit emitted through the generated Swift emitters and through OpX::emit into a buffer,
// byte for byte, decoded by OpX::decode, every setter and its fallback, and a fixed instruction sequence.
// Returns the number of failures.
int testBytecodeEmitterRoundTrip(void);

// The emission microbenchmark: the opcode mix of BytecodeEmitterBenchMix.txt emitted `rounds` times into a real
// instruction stream writer, through the C++ emitters (mode "cxx") or the Swift emitters (mode "swift", "swiftprod" with production's append form, "swiftowned" into a sink-owned buffer). Prints the
// number of instructions it emitted.
int testBytecodeEmitterBench(const char* mode, unsigned rounds);

#ifdef __cplusplus
}
#endif
