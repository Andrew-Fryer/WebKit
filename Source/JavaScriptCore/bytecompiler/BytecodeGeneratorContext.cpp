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
#include "BytecodeGeneratorContext.h"

#include "AbstractModuleRecord.h"
#include "BuiltinExecutables.h"
#include "BuiltinNames.h"
#include "BytecodeDumper.h"
#include "BytecodeGraph.h"
#include "BytecodeLivenessAnalysisInlines.h"
#include "BytecodeUseDef.h"
#include "CodeBlockHash.h"
#include "ExpressionInfoInlines.h"
#include "IndexingTypeInlines.h"
#include "JSArrayIterator.h"
#include "JSAsyncDisposableStack.h"
#include "JSAsyncFunctionGenerator.h"
#include "JSAsyncGenerator.h"
#include "JSBigInt.h"
#include "JSBigIntSwiftDigits.h"
#include "JSCInlines.h"
#include "JSCellButterfly.h"
#include "JSDisposableStack.h"
#include "JSGenerator.h"
#include "JSIteratorHelper.h"
#include "JSPropertyNameEnumerator.h"
#include "JSTemplateObjectDescriptor.h"
#include "JSWrapForValidIterator.h"
#include "Nodes.h"
#include "ParserError.h"
#include "ParserSwiftTypes.h"
#include "PreciseJumpTargetsInlines.h"
#include "ProxyObject.h"
#include "RegExp.h"
#include "SpeculatedType.h"
#include "StrongInlines.h"
#include "SymbolTableInlines.h"
#include "TemporalSwiftBoundary.h"
#include "UnlinkedEvalCodeBlock.h"
#include "UnlinkedFunctionCodeBlock.h"
#include "UnlinkedFunctionExecutable.h"
#include "UnlinkedMetadataTableInlines.h"
#include "UnlinkedModuleProgramCodeBlock.h"
#include "UnlinkedProgramCodeBlock.h"
#include "VariableEnvironmentInlines.h"
#include "YarrFlags.h"
#include "YarrInterpreterSwiftTypes.h"
#include <wtf/Scope.h>
#include <wtf/TZoneMallocInlines.h>

// JSCSwift-Swift.h declares the whole module's Swift: JSBigInt's, the parser's, Temporal's and the Yarr interpreter's too.
#include "JSCSwift-Swift.h" // NOLINT(build/include_order)

namespace JSC {

static_assert(static_cast<int32_t>(JSGenGeneratorArgument::Frame) == static_cast<int32_t>(JSGenerator::Argument::Frame));
static_assert(static_cast<int32_t>(JSGenGeneratorArgument::ResumeMode) == static_cast<int32_t>(JSGenerator::Argument::ResumeMode));
static_assert(static_cast<int32_t>(JSGenGeneratorArgument::Value) == static_cast<int32_t>(JSGenerator::Argument::Value));
static_assert(static_cast<int32_t>(JSGenGeneratorArgument::State) == static_cast<int32_t>(JSGenerator::Argument::State));
static_assert(static_cast<int32_t>(JSGenGeneratorArgument::Generator) == static_cast<int32_t>(JSGenerator::Argument::Generator));
static_assert(JSAsyncGenerator::reasonShift == 2); // BytecodeGeneratorControlFlow.swift's reasonShift.
static_assert(static_cast<unsigned>(JSGenerator::Field::State) == static_cast<unsigned>(JSAsyncGenerator::Field::State));
static_assert(!static_cast<int32_t>(JSGenGeneratorArgument::ThisValue) && !static_cast<int32_t>(JSGenerator::Argument::ThisValue));
static_assert(static_cast<int32_t>(JSGenGeneratorArgument::Frame) == static_cast<int32_t>(JSGenerator::Argument::NumberOfArguments));
static_assert(static_cast<int32_t>(JSGenGeneratorResumeMode::ThrowMode) == static_cast<int32_t>(JSGenerator::ResumeMode::ThrowMode));
static_assert(static_cast<int32_t>(JSGenGeneratorResumeMode::ReturnMode) == static_cast<int32_t>(JSGenerator::ResumeMode::ReturnMode));
static_assert(!static_cast<int32_t>(JSGenGeneratorResumeMode::NormalMode) && !static_cast<int32_t>(JSGenerator::ResumeMode::NormalMode));
static_assert(static_cast<int32_t>(JSGenGeneratorState::Init) == static_cast<int32_t>(JSGenerator::State::Init));
static_assert(static_cast<int32_t>(JSGenGeneratorState::Executing) == static_cast<int32_t>(JSGenerator::State::Executing));
static_assert(static_cast<int32_t>(JSGenAsyncGeneratorSuspendReason::Await) == static_cast<int32_t>(JSAsyncGenerator::AsyncGeneratorSuspendReason::Await));
static_assert(static_cast<int32_t>(JSGenAsyncGeneratorSuspendReason::Yield) == static_cast<int32_t>(JSAsyncGenerator::AsyncGeneratorSuspendReason::Yield));
static_assert(static_cast<int32_t>(JSGenAsyncGeneratorSuspendReason::YieldNoAwait) == static_cast<int32_t>(JSAsyncGenerator::AsyncGeneratorSuspendReason::YieldNoAwait));

// The shape that keeps the facade's address (UNSAFETY.md, "Two routes"; knowledge/cxx-state-from-swift.md).
static_assert(std::is_empty_v<BytecodeGeneratorContext>);
static_assert(!std::is_polymorphic_v<BytecodeGeneratorContext>);
static_assert(!std::is_default_constructible_v<BytecodeGeneratorContext>);
static_assert(!std::is_copy_constructible_v<BytecodeGeneratorContext>);
static_assert(!std::is_copy_assignable_v<BytecodeGeneratorContext>);
static_assert(!std::is_move_assignable_v<BytecodeGeneratorContext>);
static_assert(std::is_move_constructible_v<BytecodeGeneratorContext>);
static_assert(!std::is_trivially_destructible_v<BytecodeGeneratorContext>);

WTF_MAKE_TZONE_ALLOCATED_IMPL(BytecodeGeneratorContextState);

BytecodeGeneratorContext::BytecodeGeneratorContext(BytecodeGeneratorContext&&) { RELEASE_ASSERT_NOT_REACHED(); }
BytecodeGeneratorContext::~BytecodeGeneratorContext() { }

BytecodeGeneratorContextState::BytecodeGeneratorContextState(VM& vm)
    : m_vm(vm)
{
    auto& names = *vm.propertyNames;
    auto& builtinNames = names.builtinNames();
    // In JSGenKeyName's order. Some of the builtin names are returned as copies; their strings are the VM's.
    for (auto* impl : { names.arguments.impl(), names.length.impl(), names.name.impl(), names.underscoreProto.impl(), names.Object.impl(), builtinNames.ObjectPrivateName().impl(), names.Array.impl(), builtinNames.ArrayPrivateName().impl(), builtinNames.assertPrivateName().impl(), builtinNames.thisPrivateName().impl(), builtinNames.privateClassBrandPrivateName().impl(), builtinNames.privateBrandPrivateName().impl(), names.iteratorSymbol.impl(), names.asyncIteratorSymbol.impl(), names.returnKeyword.impl(), names.throwKeyword.impl(), names.next.impl(), names.done.impl(), names.value.impl() }) {
        m_keyNameKeys.append(makeIdentifierKey(impl, JSGenIdentifierKeySource::KeyName, m_keyNames.size()));
        m_keyNames.append(*impl);
    }
    RELEASE_ASSERT(m_keyNames.size() == static_cast<unsigned>(JSGenKeyName::Value) + 1);
}

void BytecodeGeneratorContextState::begin(ParsedRootStorage& root, const SourceCode& source, UnlinkedCodeBlock* codeBlock, const RefPtr<TDZEnvironmentLink>& parentScopeTDZVariables, const FixedVector<Identifier>* generatorOrAsyncWrapperFunctionParameterNames, const PrivateNameEnvironment* privateNameEnvironment)
{
    RELEASE_ASSERT(!m_inUse);
    m_inUse = true;
    m_root = &root;
    m_source = &source;
    m_codeBlock = makeUnique<UnlinkedCodeBlockGenerator>(m_vm, codeBlock);
    m_generatorOrAsyncWrapperFunctionParameterNames = generatorOrAsyncWrapperFunctionParameterNames;
    m_symbolTables.append(nullptr);
    m_tdzLinks.append(nullptr);
    m_tdzLinks.append(parentScopeTDZVariables);
    m_privateNames.append(nullptr);
    m_privateNames.append(privateNameEnvironment ? makeUnique<PrivateNameEnvironment>(*privateNameEnvironment) : nullptr);
    m_functions.append(nullptr);
}

// Back to the state a new context starts in, under the entry's DeferGC. The handle tables, the name tables and the
// resolution scopes keep their capacity for the next function; the kept-alive key strings keep it too, and emptying
// them drops their references. Every other container is freed, as the state's destruction
// freed it: a large function leaves no large table behind.
void BytecodeGeneratorContextState::clear()
{
    m_root = nullptr;
    m_source = nullptr;
    m_codeBlock = nullptr;
    JSInstructionStreamWriter emptyWriter;
    m_writer.swap(emptyWriter);
    codeGenerationMode = { };
    m_symbolTables.shrink(0);
    m_resolutionScopes.shrink(0);
    m_tdzLinks.shrink(0);
    m_privateNames.shrink(0);
    m_functions.shrink(0);
    m_classElementDefinitions.clear();
    m_generatorFrameSymbolTable.clear();
    m_generatorOrAsyncWrapperFunctionParameterNames = nullptr;
    m_identifierList.clear();
    m_snapshotNames.shrink(0);
    m_keyAlive.shrink(0);
    m_snapshotBits.shrink(0);
    m_templateRawStrings.clear();
    m_templateCookedStrings.clear();
    m_templateObjectDescriptors.clear();
    m_templateDescriptors.clear();
    m_constantArray.clear();
    m_bitVectorList.clear();
    m_yieldPoints.clear();
    m_yieldLiveness.clear();
    m_yieldSlotCounts.clear();
    m_liveLocalsBitVectorIndices.clear();
    m_rewriteOffsets.clear();
    m_rewriteBuffer.shrink(0);
    m_instructionStarts.shrink(0);
    m_lastInstructionStart = noInstructionStart;
    m_instructionStartsMoved = false;
    m_inUse = false;
}

// The length of the instruction at offset, which traps unless the instruction is whole and ends by end.
static unsigned wholeInstructionLength(JSInstructionStreamWriter& writer, unsigned offset, unsigned end)
{
    size_t length = bytecodeGeneratorInstructionLength(writer.m_instructions.span().subspan(offset, end - offset));
    RELEASE_ASSERT(length);
    return length;
}

void BytecodeGeneratorContextState::recordInstructionStart(unsigned offset)
{
    size_t word = offset / 64;
    // grow() leaves new words of a scalar Vector uninitialized, and clear() keeps the capacity, so a new word is appended
    // as zero: otherwise it would hold an earlier function's starts.
    while (word >= m_instructionStarts.size())
        m_instructionStarts.append(0);
    m_instructionStarts[word] |= uint64_t { 1 } << (offset % 64);
}

// The starts a walk of the stream finds, every instruction checked whole as it is reached: all of them, a superset of
// those the appends record.
void BytecodeGeneratorContextState::recordInstructionStartsAfterRewrite()
{
    m_instructionStarts.shrink(0);
    m_lastInstructionStart = noInstructionStart;
    for (unsigned offset = 0, end = m_writer.size(); offset < end;) {
        recordInstructionStart(offset);
        m_lastInstructionStart = offset;
        offset += wholeInstructionLength(m_writer, offset, end);
    }
    m_instructionStartsMoved = false;
}

void BytecodeGeneratorContext::setHasCheckpoints() { state().codeBlock().setHasCheckpoints(); }

void BytecodeGeneratorContext::rewind(unsigned offset)
{
    auto& s = state();
    auto& writer = s.writer();
    s.recordInstructionStartsIfMoved();
    // The peephole optimizations take back only the last instruction, once.
    RELEASE_ASSERT(offset < writer.size() && offset <= writer.position() && offset == s.m_lastInstructionStart);
    auto ref = writer.ref(offset);
    writer.rewind(ref);
    s.m_lastInstructionStart = BytecodeGeneratorContextState::noInstructionStart;
    size_t word = offset / 64;
    if (word < s.m_instructionStarts.size()) {
        s.m_instructionStarts.shrink(word + 1);
        s.m_instructionStarts[word] &= (uint64_t { 1 } << (offset % 64)) - 1;
    }
}

void BytecodeGeneratorContext::addOutOfLineJumpTarget(unsigned instructionOffset, int target)
{
    RELEASE_ASSERT(instructionOffset < position());
    state().codeBlock().addOutOfLineJumpTarget(instructionOffset, target);
}

bool BytecodeGeneratorContext::finalizeCodeBlock()
{
    auto& s = state();
    // Every instruction in the stream is whole, patched bytes included, which is what the readers after the generator
    // decode: each recorded start is that of a whole instruction, and the last instruction ends the stream.
    s.recordInstructionStartsIfMoved();
    unsigned end = s.writer().size();
    unsigned last = s.m_lastInstructionStart;
    if (last != BytecodeGeneratorContextState::noInstructionStart)
        RELEASE_ASSERT(last + wholeInstructionLength(s.writer(), last, end) == end);
#if ASSERT_ENABLED
    size_t walkedRecordedStarts = 0;
    unsigned walkedLast = BytecodeGeneratorContextState::noInstructionStart;
    for (unsigned offset = 0; offset < end;) {
        walkedRecordedStarts += s.isInstructionStart(offset);
        walkedLast = offset;
        offset += wholeInstructionLength(s.writer(), offset, end);
    }
    size_t recordedStarts = 0;
    for (uint64_t word : s.m_instructionStarts)
        recordedStarts += std::popcount(word);
    ASSERT(walkedRecordedStarts == recordedStarts);
    ASSERT(last == BytecodeGeneratorContextState::noInstructionStart || last == walkedLast);
#endif
    return s.codeBlock().finalize(s.writer().finalize());
}

unsigned BytecodeGeneratorContext::numCalleeLocals() { return state().codeBlock().numCalleeLocals(); }
void BytecodeGeneratorContext::setNumCalleeLocals(unsigned count) { state().codeBlock().setNumCalleeLocals(count); }
unsigned BytecodeGeneratorContext::numVars() { return state().codeBlock().numVars(); }
void BytecodeGeneratorContext::setNumVars(unsigned count) { state().codeBlock().setNumVars(count); }
unsigned BytecodeGeneratorContext::addMetadata(OpcodeID opcodeID)
{
    // Swift can make any OpcodeID (an unscoped enum imports with a raw-value initializer); addEntry indexes a table
    // of the opcodes that have metadata with it.
    RELEASE_ASSERT(opcodeID < NUMBER_OF_BYTECODE_WITH_METADATA);
    return state().codeBlock().metadata().addEntry(opcodeID);
}
unsigned BytecodeGeneratorContext::addValueProfile()
{
    return state().codeBlock().metadata().addValueProfile();
}
unsigned BytecodeGeneratorContext::addUnaryArithProfile()
{
    return state().codeBlock().addUnaryArithProfile();
}
unsigned BytecodeGeneratorContext::addBinaryArithProfile()
{
    return state().codeBlock().addBinaryArithProfile();
}

unsigned BytecodeGeneratorContext::addIdentifier(JSGenIdentifierKey identifierKey)
{
    auto& s = state();
    auto& codeBlock = s.codeBlock();
    unsigned index = codeBlock.numberOfIdentifiers();
    auto* impl = identifierForKey(identifierKey);
    codeBlock.addIdentifier(impl ? Identifier::fromUid(s.vm(), impl) : Identifier());
    return index;
}

void BytecodeGeneratorContext::setNumParameters(unsigned count) { state().codeBlock().setNumParameters(count); }
JSGenValue BytecodeGeneratorContext::encodedNumber(int32_t value) { return JSGenValue(jsNumber(value)); }
JSGenValue BytecodeGeneratorContext::encodedNumber(uint32_t value) { return JSGenValue(jsNumber(value)); }
JSGenValue BytecodeGeneratorContext::encodedNumber(double value) { return JSGenValue(jsNumber(value)); }
JSGenValue BytecodeGeneratorContext::encodedNull() { return JSGenValue(jsNull()); }
JSGenValue BytecodeGeneratorContext::encodedUndefined() { return JSGenValue(jsUndefined()); }
JSGenValue BytecodeGeneratorContext::encodedEmpty() { return JSGenValue(JSValue()); }
JSGenValue BytecodeGeneratorContext::encodedBoolean(bool value) { return JSGenValue(jsBoolean(value)); }

JSGenValue BytecodeGeneratorContext::encodedAsDoubleIfInt32(JSGenValue encoded)
{
    JSValue value = encoded.value();
    return value.isInt32() ? JSGenValue(jsDoubleNumber(value.asNumber())) : encoded;
}

bool BytecodeGeneratorContext::encodedIsBoolean(JSGenValue value) { return value.value().isBoolean(); }
bool BytecodeGeneratorContext::encodedIsInt32(JSGenValue value) { return value.value().isInt32(); }

int32_t BytecodeGeneratorContext::encodedAsInt32(JSGenValue encoded)
{
    JSValue value = encoded.value();
    RELEASE_ASSERT(value.isInt32());
    return value.asInt32();
}

unsigned BytecodeGeneratorContext::addConstant(JSGenValue value, SourceCodeRepresentation representation)
{
    return state().codeBlock().addConstant(value.value(), representation);
}
unsigned BytecodeGeneratorContext::addLinkTimeConstant(LinkTimeConstant constant)
{
    return state().codeBlock().addConstant(constant);
}
JSGenValue BytecodeGeneratorContext::makeString(const Identifier& identifier) { return JSGenValue(jsString(state().vm(), identifier.string())); }

// BytecodeGenerator::stringForArrayBufferElement: the VM's canonical string for the atom, adding no constant; `existing` is
// the generator's string constant for it, or empty. Bytecode generation runs under DeferGC, so the string stays alive until
// the butterfly holds it.
JSGenValue BytecodeGeneratorContext::stringForArrayBufferElement(const Identifier& identifier, JSGenValue existing)
{
    RELEASE_ASSERT(existing.isEmpty() || (existing.value().isString() && !asString(existing.value())->isRope()));
    RELEASE_ASSERT(identifier.impl());
    VM& vm = state().vm();
    return JSGenValue(JSValue(vm.atomStringToJSStringMap.ensureValue(identifier.impl(), [&] -> JSString* {
        if (!existing.isEmpty())
            return asString(existing.value());
        return jsString(vm, identifier.string());
    })));
}
JSGenValue BytecodeGeneratorContext::makeOwnedString(const Identifier& identifier) { return JSGenValue(jsOwnedString(state().vm(), identifier.string())); }

JSGenValue BytecodeGeneratorContext::makeBigInt(const Identifier& identifier, uint8_t radix, bool sign)
{
    VM& vm = state().vm();
    DeferTermination deferScope(vm);
    auto scope = DECLARE_TOP_EXCEPTION_SCOPE(vm);
    auto parseIntSign = sign ? JSBigInt::ParseIntSign::Signed : JSBigInt::ParseIntSign::Unsigned;
    JSValue bigInt = JSBigInt::parseInt(nullptr, vm, identifier.string(), radix, JSBigInt::ErrorParseMode::ThrowExceptions, parseIntSign);
    scope.assertNoException();
    return JSGenValue(bigInt);
}

unsigned BytecodeGeneratorContext::addSymbolTableConstant(JSGenSymbolTable table)
{
    auto& s = state();
    return s.codeBlock().addConstant(&s.symbolTable(table));
}
void BytecodeGeneratorContext::addExpressionInfo(unsigned instructionOffset, unsigned divot, unsigned startOffset, unsigned endOffset) { state().codeBlock().addExpressionInfo(instructionOffset, divot, startOffset, endOffset); }
void BytecodeGeneratorContext::addTypeProfilerExpressionInfo(unsigned instructionOffset, unsigned startDivot, unsigned endDivot) { state().codeBlock().addTypeProfilerExpressionInfo(instructionOffset, startDivot, endDivot); }
void BytecodeGeneratorContext::addOpProfileControlFlowBytecodeOffset(unsigned offset) { state().codeBlock().addOpProfileControlFlowBytecodeOffset(offset); }
void BytecodeGeneratorContext::addExceptionHandler(const UnlinkedHandlerInfo& handler) { state().codeBlock().addExceptionHandler(handler); }
unsigned BytecodeGeneratorContext::addFunctionDecl(JSGenFunctionExecutable function)
{
    auto& s = state();
    RELEASE_ASSERT(function.index); // Entry 0 is null, and Swift can make JSGenFunctionExecutable().
    return s.codeBlock().addFunctionDecl(s.m_functions[function.index]);
}
unsigned BytecodeGeneratorContext::addFunctionExpr(JSGenFunctionExecutable function)
{
    auto& s = state();
    RELEASE_ASSERT(function.index); // Entry 0 is null, and Swift can make JSGenFunctionExecutable().
    return s.codeBlock().addFunctionExpr(s.m_functions[function.index]);
}

JSGenValue BytecodeGeneratorContext::constantValue(VirtualRegister reg)
{
    RELEASE_ASSERT(reg.isConstant() && static_cast<unsigned>(reg.toConstantIndex()) < state().codeBlock().numberOfConstantRegisters());
    return JSGenValue(state().codeBlock().getConstant(reg));
}

TriState BytecodeGeneratorContext::pureToBoolean(JSGenValue value) { return value.value().pureToBoolean(); }

JSGenConstantString BytecodeGeneratorContext::constantStringKind(VirtualRegister reg)
{
    JSValue value = constantValue(reg).value();
    if (!value.isString())
        return JSGenConstantString::NotString;
    String string = asString(value)->tryGetValue();
    if (string.isEmpty())
        return JSGenConstantString::Empty;
    static constexpr std::pair<ASCIILiteral, JSGenConstantString> names[] = {
        { "u"_s, JSGenConstantString::U }, { "undefined"_s, JSGenConstantString::Undefined }, { "boolean"_s, JSGenConstantString::Boolean },
        { "number"_s, JSGenConstantString::Number }, { "string"_s, JSGenConstantString::String }, { "symbol"_s, JSGenConstantString::Symbol },
        { "bigint"_s, JSGenConstantString::BigInt }, { "object"_s, JSGenConstantString::Object }, { "function"_s, JSGenConstantString::Function },
    };
    for (auto& [name, kind] : names) {
        if (string == name)
            return kind;
    }
    return JSGenConstantString::Other;
}

Identifier BytecodeGeneratorContext::commonIdentifier(JSGenCommonIdentifier identifier)
{
    auto& names = *state().vm().propertyNames;
    switch (identifier) {
    case JSGenCommonIdentifier::Length:
        return names.length;
    case JSGenCommonIdentifier::InstanceFieldInitializerPrivateName:
        return names.builtinNames().instanceFieldInitializerPrivateName();
    case JSGenCommonIdentifier::PrivateBrandPrivateName:
        return names.builtinNames().privateBrandPrivateName();
    case JSGenCommonIdentifier::PrivateClassBrandPrivateName:
        return names.builtinNames().privateClassBrandPrivateName();
    case JSGenCommonIdentifier::Object:
        return names.Object;
    case JSGenCommonIdentifier::ObjectPrivateName:
        return names.builtinNames().ObjectPrivateName();
    case JSGenCommonIdentifier::Array:
        return names.Array;
    case JSGenCommonIdentifier::ArrayPrivateName:
        return names.builtinNames().ArrayPrivateName();
    case JSGenCommonIdentifier::ThisPrivateName:
        return names.builtinNames().thisPrivateName();
    case JSGenCommonIdentifier::NewTargetLocalPrivateName:
        return names.builtinNames().newTargetLocalPrivateName();
    case JSGenCommonIdentifier::DerivedConstructorPrivateName:
        return names.builtinNames().derivedConstructorPrivateName();
    case JSGenCommonIdentifier::Name:
        return names.name;
    case JSGenCommonIdentifier::Arguments:
        return names.arguments;
    case JSGenCommonIdentifier::EmptyIdentifier:
        return names.emptyIdentifier;
    case JSGenCommonIdentifier::Eval:
        return names.eval;
    case JSGenCommonIdentifier::HomeObjectPrivateName:
        return names.builtinNames().homeObjectPrivateName();
    case JSGenCommonIdentifier::GetPrivateName:
        return names.builtinNames().getPrivateName();
    case JSGenCommonIdentifier::SetPrivateName:
        return names.builtinNames().setPrivateName();
    case JSGenCommonIdentifier::CallPublicName:
        return names.builtinNames().callPublicName();
    case JSGenCommonIdentifier::AssertPrivateName:
        return names.builtinNames().assertPrivateName();
    case JSGenCommonIdentifier::UnderscoreProto:
        return names.underscoreProto;
    case JSGenCommonIdentifier::HasOwnProperty:
        return names.hasOwnProperty;
    case JSGenCommonIdentifier::Construct:
        return names.construct;
    case JSGenCommonIdentifier::ApplyPublicName:
        return names.builtinNames().applyPublicName();
    case JSGenCommonIdentifier::Prototype:
        return names.prototype;
    case JSGenCommonIdentifier::Constructor:
        return names.constructor;
    }
    RELEASE_ASSERT_NOT_REACHED();
}

// emitReadOnlyExceptionIfNeeded's message.
Identifier BytecodeGeneratorContext::readonlyPropertyWriteErrorMessage()
{
    return Identifier::fromString(state().vm(), ReadonlyPropertyWriteError);
}

// emitRequireObjectCoercibleForDestructuring's message for a named property; nullopt where tryMakeString fails.
std::optional<Identifier> BytecodeGeneratorContext::destructuringErrorMessage(const Identifier& propertyName)
{
    auto errorMessageStr = tryMakeString("Cannot destructure property '"_s, propertyName.string(), "' from null or undefined value"_s);
    if (!errorMessageStr) [[unlikely]]
        return std::nullopt;
    return Identifier::fromString(state().vm(), errorMessageStr);
}

IndexingType BytecodeGeneratorContext::leastUpperBoundOfIndexingTypeAndValue(IndexingType type, JSGenValue value) { return JSC::leastUpperBoundOfIndexingTypeAndValue(type, value.value()); }

// Every taker of the list hashes or keeps its names, so none is null.
void BytecodeGeneratorContext::identifierListAppend(const Identifier& identifier)
{
    RELEASE_ASSERT(identifier.impl());
    state().m_identifierList.append(identifier);
}

void BytecodeGeneratorContext::setHasTailCalls() { state().codeBlock().setHasTailCalls(); }

// emitSpreadElements' bitVector.set(argv.size(), ...): one bit per element, in order.
void BytecodeGeneratorContext::bitVectorListAppend(bool bit) { state().m_bitVectorList.append(bit); }

unsigned BytecodeGeneratorContext::takeBitVectorListAsBitVector()
{
    BitVector bitVector;
    auto bits = std::exchange(state().m_bitVectorList, { });
    for (size_t i = 0; i < bits.size(); ++i)
        bitVector.set(i, bits[i]);
    return state().codeBlock().addBitVector(WTF::move(bitVector));
}

unsigned BytecodeGeneratorContext::takeIdentifierListAsSetConstant()
{
    IdentifierSet set;
    for (auto& identifier : std::exchange(state().m_identifierList, { }))
        set.add(identifier.impl());
    return state().codeBlock().addSetConstant(WTF::move(set));
}

void BytecodeGeneratorContext::takeIdentifierListAsEvalVariables()
{
    auto* codeBlock = state().codeBlock().codeBlock();
    RELEASE_ASSERT(codeBlock->codeType() == EvalCode);
    static_cast<UnlinkedEvalCodeBlock*>(codeBlock)->adoptVariables(std::exchange(state().m_identifierList, { }));
}

void BytecodeGeneratorContext::takeIdentifierListAsEvalHoistingCandidates()
{
    auto* codeBlock = state().codeBlock().codeBlock();
    RELEASE_ASSERT(codeBlock->codeType() == EvalCode);
    static_cast<UnlinkedEvalCodeBlock*>(codeBlock)->adoptFunctionHoistingCandidates(std::exchange(state().m_identifierList, { }));
}

unsigned BytecodeGeneratorContext::addSwitchJumpTable()
{
    auto& codeBlock = state().codeBlock();
    codeBlock.addUnlinkedSwitchJumpTable();
    return codeBlock.numberOfUnlinkedSwitchJumpTables() - 1;
}
unsigned BytecodeGeneratorContext::addStringSwitchJumpTable()
{
    auto& codeBlock = state().codeBlock();
    codeBlock.addUnlinkedStringSwitchJumpTable();
    return codeBlock.numberOfUnlinkedStringSwitchJumpTables() - 1;
}

void BytecodeGeneratorContext::initSimpleJumpTable(unsigned table, int32_t min, unsigned count, bool isList)
{
    auto& jumpTable = state().codeBlock().unlinkedSwitchJumpTable(table);
    jumpTable.m_min = min;
    jumpTable.m_isList = isList;
    jumpTable.m_branchOffsets = FixedVector<int32_t>(count);
    std::ranges::fill(jumpTable.m_branchOffsets, 0);
}

void BytecodeGeneratorContext::setSimpleJumpTableOffset(unsigned table, unsigned index, int32_t offset) { state().codeBlock().unlinkedSwitchJumpTable(table).m_branchOffsets[index] = offset; }
void BytecodeGeneratorContext::setSimpleJumpTableDefault(unsigned table, int32_t offset) { state().codeBlock().unlinkedSwitchJumpTable(table).m_defaultOffset = offset; }

void bytecodeGeneratorFillStringJumpTable(BytecodeGeneratorContext& context, unsigned table, std::span<const int32_t> clauses NOESCAPE, int32_t defaultOffset)
{
    RELEASE_ASSERT(!(clauses.size() % 2));
    auto& jumpTable = context.state().codeBlock().unlinkedStringSwitchJumpTable(table);
    for (size_t i = 0; i < clauses.size(); i += 2) {
        Identifier clause = context.parseIdentifier(JSParseIdentifier { static_cast<uint32_t>(clauses[i]) });
        auto* impl = clause.impl();
        RELEASE_ASSERT(impl);
        auto result = jumpTable.m_offsetTable.add(impl, UnlinkedStringJumpTable::OffsetLocation { clauses[i + 1], 0 });
        if (result.isNewEntry) {
            result.iterator->value.m_indexInTable = jumpTable.m_offsetTable.size() - 1;
            jumpTable.m_minLength = std::min(jumpTable.m_minLength, impl->length());
            jumpTable.m_maxLength = std::max(jumpTable.m_maxLength, impl->length());
        }
    }
    jumpTable.m_defaultOffset = defaultOffset;
    if (jumpTable.m_offsetTable.isEmpty()) {
        jumpTable.m_minLength = 0;
        jumpTable.m_maxLength = 0;
    }
}

void bytecodeGeneratorFillSimpleJumpTable(BytecodeGeneratorContext& context, unsigned table, int32_t min, bool isList, std::span<const int32_t> branchOffsets NOESCAPE, int32_t defaultOffset)
{
    auto& jumpTable = context.state().codeBlock().unlinkedSwitchJumpTable(table);
    jumpTable.m_min = min;
    jumpTable.m_isList = isList;
    jumpTable.m_branchOffsets = FixedVector<int32_t>(branchOffsets);
    jumpTable.m_defaultOffset = defaultOffset;
}

#define JSC_CHECK_SCOPE_TYPE(name) static_assert(static_cast<unsigned>(JSGenScopeType::name) == static_cast<unsigned>(SymbolTable::name));
JSC_CHECK_SCOPE_TYPE(VarScope)
JSC_CHECK_SCOPE_TYPE(GlobalLexicalScope)
JSC_CHECK_SCOPE_TYPE(LexicalScope)
JSC_CHECK_SCOPE_TYPE(CatchScope)
JSC_CHECK_SCOPE_TYPE(CatchScopeWithSimpleParameter)
JSC_CHECK_SCOPE_TYPE(FunctionNameScope)
#undef JSC_CHECK_SCOPE_TYPE

JSGenSymbolTable BytecodeGeneratorContext::createSymbolTable(JSGenScopeType type)
{
    auto& s = state();
    auto* table = SymbolTable::create(s.vm());
    table->setScopeType(static_cast<SymbolTable::ScopeType>(type));
    s.m_symbolTables.append(table);
    return { static_cast<uint32_t>(s.m_symbolTables.size() - 1) };
}

JSGenSymbolTable BytecodeGeneratorContext::cloneScopePart(JSGenSymbolTable table)
{
    auto& s = state();
    s.m_symbolTables.append(s.symbolTable(table).cloneScopePart(s.vm(), SymbolTable::PropagateCloneInvalidationToOriginal::No));
    return { static_cast<uint32_t>(s.m_symbolTables.size() - 1) };
}

void BytecodeGeneratorContext::setUsesSloppyEval(JSGenSymbolTable table, bool value) { state().symbolTable(table).setUsesSloppyEval(value); }
// A symbol table hashes its keys, so none of these takes a null name.
void BytecodeGeneratorContext::symbolTableAdd(JSGenSymbolTable table, const Identifier& name, SymbolTableEntry entry)
{
    RELEASE_ASSERT(name.impl());
    state().symbolTable(table).add(NoLockingNecessary, name.impl(), WTF::move(entry));
}

void BytecodeGeneratorContext::symbolTableSet(JSGenSymbolTable table, const Identifier& name, SymbolTableEntry entry)
{
    RELEASE_ASSERT(name.impl());
    state().symbolTable(table).set(NoLockingNecessary, name.impl(), WTF::move(entry));
}

SymbolTableEntry::Fast BytecodeGeneratorContext::symbolTableGet(JSGenSymbolTable table, const Identifier& name)
{
    RELEASE_ASSERT(name.impl());
    return state().symbolTable(table).get(NoLockingNecessary, name.impl());
}

SymbolTableEntry::Fast BytecodeGeneratorContext::symbolTableGet(JSGenSymbolTable table, JSGenIdentifierKey identifierKey)
{
    auto* impl = identifierForKey(identifierKey);
    RELEASE_ASSERT(impl);
    return state().symbolTable(table).get(NoLockingNecessary, impl);
}

JSGenScopeType BytecodeGeneratorContext::symbolTableScopeType(JSGenSymbolTable table) { return static_cast<JSGenScopeType>(state().symbolTable(table).scopeType()); }

void BytecodeGeneratorContext::pushResolutionScope(JSGenSymbolTable table, bool isWithScope) { state().m_resolutionScopes.append({ table, isWithScope }); }

void BytecodeGeneratorContext::popResolutionScope()
{
    auto& scopes = state().m_resolutionScopes;
    RELEASE_ASSERT(!scopes.isEmpty());
    scopes.removeLast();
}

unsigned BytecodeGeneratorContext::resolutionScopeCount() { return state().m_resolutionScopes.size(); }

// The loop variable() ran in Swift, one symbolTableGet a level: from the top, a with scope ends it, and the first table
// holding the name answers.
JSGenResolvedVariable BytecodeGeneratorContext::resolveVariable(JSGenIdentifierKey identifierKey)
{
    auto& s = state();
    auto* impl = identifierForKey(identifierKey);
    RELEASE_ASSERT(impl);
    for (size_t index = s.m_resolutionScopes.size(); index--;) {
        auto scope = s.m_resolutionScopes[index];
        if (scope.isWithScope)
            return { };
        auto& table = s.symbolTable(scope.table);
        auto entry = table.get(NoLockingNecessary, impl);
        if (entry.isNull())
            continue;
        return { static_cast<int32_t>(index), entry, static_cast<JSGenScopeType>(table.scopeType()) };
    }
    return { };
}
ScopeOffset BytecodeGeneratorContext::takeNextScopeOffset(JSGenSymbolTable table) { return state().symbolTable(table).takeNextScopeOffset(NoLockingNecessary); }
void BytecodeGeneratorContext::symbolTableAddPrivateName(JSGenSymbolTable table, const Identifier& name, PrivateNameEntry entry)
{
    RELEASE_ASSERT(name.impl());
    state().symbolTable(table).addPrivateName(name.impl(), entry);
}

unsigned BytecodeGeneratorContext::symbolTableSnapshot(JSGenSymbolTable table)
{
    auto& s = state();
    s.m_snapshotNames.clear();
    auto& symbolTable = s.symbolTable(table);
    ConcurrentJSLocker locker(NoLockingNecessary);
    for (auto iterator = symbolTable.begin(locker); iterator != symbolTable.end(locker); ++iterator)
        s.m_snapshotNames.append(iterator->key);
    return s.m_snapshotNames.size();
}

// The map PropertyListNode::emitBytecode groups private getters and setters in (its value does not reach the order),
// filled in list order; the order is the table's, set by the private names' symbol hashes.
unsigned BytecodeGeneratorContext::takeIdentifierListAsPrivateAccessorOrder()
{
    auto& s = state();
    auto names = std::exchange(s.m_identifierList, { });
    HashMap<UniquedStringImpl*, unsigned, IdentifierRepHash> privateAccessorMap;
    for (auto& name : names) {
        RELEASE_ASSERT(name.impl());
        privateAccessorMap.add(name.impl(), 0);
    }
    s.m_snapshotNames.clear();
    for (auto& entry : privateAccessorMap)
        s.m_snapshotNames.append(entry.key);
    return s.m_snapshotNames.size();
}

Identifier BytecodeGeneratorContext::snapshotName(unsigned index) { return Identifier::fromUid(state().vm(), state().m_snapshotNames[index].get()); }
void BytecodeGeneratorContext::setGeneratorFrameSymbolTable(JSGenSymbolTable table)
{
    auto& s = state();
    s.m_generatorFrameSymbolTable.set(s.vm(), &s.symbolTable(table));
}

unsigned BytecodeGeneratorContext::environmentSnapshot(uint32_t environment)
{
    auto& s = state();
    s.m_snapshotNames.clear();
    s.m_snapshotBits.clear();
    for (auto& entry : s.root().environment(environment)) {
        s.m_snapshotNames.append(entry.key);
        s.m_snapshotBits.append(entry.value.bits());
    }
    return s.m_snapshotNames.size();
}

uint16_t BytecodeGeneratorContext::snapshotBits(unsigned index) { return state().m_snapshotBits[index]; }

// The string is read from the source the handle names, by index (each table's own bounds check stays); the address is
// only compared, in the Debug check.
UniquedStringImpl* BytecodeGeneratorContext::identifierForKey(JSGenIdentifierKey identifierKey)
{
    auto& s = state();
    unsigned index = identifierKey.handle >> identifierKeySourceBits;
    UniquedStringImpl* impl = nullptr;
    switch (static_cast<JSGenIdentifierKeySource>(identifierKey.handle & ((1u << identifierKeySourceBits) - 1))) {
    case JSGenIdentifierKeySource::Null:
        break;
    case JSGenIdentifierKeySource::Parse:
        impl = s.root().identifierOrNull(index);
        break;
    case JSGenIdentifierKeySource::KeyName:
        impl = s.m_keyNames[index].ptr();
        break;
    case JSGenIdentifierKeySource::KeptAlive:
        impl = s.m_keyAlive[index].ptr();
        break;
    }
    ASSERT(std::bit_cast<uintptr_t>(impl) == identifierKey.address);
    return impl;
}

// The string stays referenced until clear(), so no other string can take its address while the generator holds the
// key. A run of keys of one string (a loop asking again) keeps one reference.
JSGenIdentifierKey BytecodeGeneratorContext::identifierKey(const Identifier& identifier)
{
    auto* impl = identifier.impl();
    if (!impl)
        return { };
    auto& kept = state().m_keyAlive;
    if (kept.isEmpty() || kept.last().ptr() != impl)
        kept.append(*impl);
    return makeIdentifierKey(impl, JSGenIdentifierKeySource::KeptAlive, kept.size() - 1);
}

Identifier BytecodeGeneratorContext::parseIdentifier(JSParseIdentifier identifier)
{
    auto* result = state().root().identifierOrNull(identifier.index);
    return result ? Identifier::fromUid(state().vm(), result) : Identifier();
}

Identifier BytecodeGeneratorContext::wellKnownName(JSGenName name)
{
    auto& names = *state().vm().propertyNames;
    switch (name) {
    case JSGenName::Arguments: return names.arguments;
    case JSGenName::ThisPrivateName: return names.builtinNames().thisPrivateName();
    case JSGenName::NewTargetLocalPrivateName: return names.builtinNames().newTargetLocalPrivateName();
    case JSGenName::DerivedConstructorPrivateName: return names.builtinNames().derivedConstructorPrivateName();
    case JSGenName::PrivateClassBrandPrivateName: return names.builtinNames().privateClassBrandPrivateName();
    case JSGenName::PrivateBrandPrivateName: return names.builtinNames().privateBrandPrivateName();
    case JSGenName::StarNamespacePrivateName: return names.starNamespacePrivateName;
    case JSGenName::MetaPrivateName: return names.builtinNames().metaPrivateName();
    }
    RELEASE_ASSERT_NOT_REACHED();
}

uint32_t BytecodeGeneratorContext::createEnvironment() { return state().root().addEnvironment({ }); }

void BytecodeGeneratorContext::environmentAdd(uint32_t environment, const Identifier& identifier, uint16_t bits)
{
    // The scope code adds the parameter, function name and arrow function context scopes' names, which are only these.
    // The traits are private to the entry, so their bits are read from entries that have one each.
    VariableEnvironmentEntry captured;
    captured.setIsCaptured();
    VariableEnvironmentEntry constant;
    constant.setIsConst();
    VariableEnvironmentEntry let;
    let.setIsLet();
    RELEASE_ASSERT(!(bits & ~(captured.bits() | constant.bits() | let.bits())));
    RELEASE_ASSERT(identifier.impl());
    auto& entry = state().root().environment(environment).add(identifier.impl()).iterator->value;
    if (bits & captured.bits())
        entry.setIsCaptured();
    if (bits & constant.bits())
        entry.setIsConst();
    if (bits & let.bits())
        entry.setIsLet();
}

unsigned BytecodeGeneratorContext::environmentSize(uint32_t environment) { return state().root().environment(environment).size(); }
void BytecodeGeneratorContext::environmentMarkAllVariablesAsCaptured(uint32_t environment) { state().root().environment(environment).markAllVariablesAsCaptured(); }
bool BytecodeGeneratorContext::environmentIsEverythingCaptured(uint32_t environment) { return state().root().environment(environment).isEverythingCaptured(); }
bool BytecodeGeneratorContext::environmentCaptures(uint32_t environment, const Identifier& identifier)
{
    RELEASE_ASSERT(identifier.impl());
    return state().root().environment(environment).captures(identifier.impl());
}

bool BytecodeGeneratorContext::trySetArgumentsLength(JSGenSymbolTable table, unsigned length)
{
    auto& s = state();
    return s.symbolTable(table).trySetArgumentsLength(s.vm(), length);
}
bool BytecodeGeneratorContext::trySetArgumentOffset(JSGenSymbolTable table, unsigned argument, ScopeOffset offset)
{
    auto& s = state();
    return s.symbolTable(table).trySetArgumentOffset(s.vm(), argument, offset);
}

void BytecodeGeneratorContext::setVariableDeclarations(uint32_t environment)
{
    auto& s = state();
    auto* codeBlock = s.codeBlock().codeBlock();
    if (codeBlock->codeType() == ModuleCode) {
        static_cast<UnlinkedModuleProgramCodeBlock*>(codeBlock)->setVariableDeclarations(s.root().environment(environment));
        return;
    }
    RELEASE_ASSERT(codeBlock->codeType() == GlobalCode);
    static_cast<UnlinkedProgramCodeBlock*>(codeBlock)->setVariableDeclarations(s.root().environment(environment));
}

void BytecodeGeneratorContext::setLexicalDeclarations(uint32_t environment)
{
    auto& s = state();
    auto* codeBlock = s.codeBlock().codeBlock();
    RELEASE_ASSERT(codeBlock->codeType() == GlobalCode);
    static_cast<UnlinkedProgramCodeBlock*>(codeBlock)->setLexicalDeclarations(s.root().environment(environment));
}

void BytecodeGeneratorContext::setModuleEnvironmentSymbolTableConstantRegisterOffset(int offset)
{
    auto* codeBlock = state().codeBlock().codeBlock();
    RELEASE_ASSERT(codeBlock->codeType() == ModuleCode);
    static_cast<UnlinkedModuleProgramCodeBlock*>(codeBlock)->setModuleEnvironmentSymbolTableConstantRegisterOffset(offset);
}

// The constructors' "Cannot call a (class) constructor <name> without |new|"; false when the name is empty or the
// string cannot be made, and the generator throws the message without the name.
bool BytecodeGeneratorContext::constructorCallErrorMessage(const Identifier& constructorName, bool isClassConstructor, Identifier& message)
{
    String name = constructorName.string();
    if (!name || name.isEmpty())
        return false;
    auto messageString = isClassConstructor
        ? tryMakeString("Cannot call a class constructor "_s, name, " without |new|"_s)
        : tryMakeString("Cannot call a constructor "_s, name, " without |new|"_s);
    if (!messageString)
        return false;
    message = Identifier::fromString(state().vm(), messageString);
    return true;
}

bool BytecodeGeneratorContext::environmentHasCapturedVariables(uint32_t environment) { return state().root().environment(environment).hasCapturedVariables(); }

std::optional<uint16_t> BytecodeGeneratorContext::environmentFind(uint32_t environment, const Identifier& identifier)
{
    RELEASE_ASSERT(identifier.impl());
    auto& variables = state().root().environment(environment);
    auto iterator = variables.find(identifier.impl());
    if (iterator == variables.end())
        return std::nullopt;
    return iterator->value.bits();
}

unsigned BytecodeGeneratorContext::environmentPrivateNamesSize(uint32_t environment) { return state().root().environment(environment).privateNamesSize(); }

std::optional<PrivateNameEntry> BytecodeGeneratorContext::environmentPrivateNameFind(uint32_t environment, const Identifier& identifier)
{
    RELEASE_ASSERT(identifier.impl());
    auto* privateEnvironment = state().root().environment(environment).privateNameEnvironment();
    if (!privateEnvironment)
        return std::nullopt;
    auto iterator = privateEnvironment->find(identifier.impl());
    if (iterator == privateEnvironment->end())
        return std::nullopt;
    return iterator->value;
}

Identifier BytecodeGeneratorContext::functionMetadataName(uint32_t functionMetadata)
{
    auto& s = state();
    return Identifier::fromUid(s.vm(), s.root().functionMetadata(functionMetadata).ident());
}

JSGenFunctionMetadataTraits BytecodeGeneratorContext::functionMetadataTraits(uint32_t functionMetadata)
{
    auto& metadata = state().root().functionMetadata(functionMetadata);
    return { metadata.parseMode(), metadata.constructorKind(), metadata.privateBrandRequirement(), metadata.isConstructorAndNeedsClassFieldInitializer(), metadata.isSloppyModeHoistedFunction() };
}

unsigned BytecodeGeneratorContext::environmentUsingDeclarationCount(uint32_t environment) { return state().root().environment(environment).usingDeclarationCount(); }
bool BytecodeGeneratorContext::environmentHasUsingDeclaration(uint32_t environment) { return state().root().environment(environment).hasUsingDeclaration(); }
bool BytecodeGeneratorContext::environmentHasAwaitUsingDeclaration(uint32_t environment) { return state().root().environment(environment).hasAwaitUsingDeclaration(); }
bool BytecodeGeneratorContext::environmentHasPrivateNames(uint32_t environment) { return state().root().environment(environment).privateNamesSize(); }
bool BytecodeGeneratorContext::environmentHasInstancePrivateMethodOrAccessor(uint32_t environment) { return state().root().environment(environment).hasInstancePrivateMethodOrAccessor(); }
bool BytecodeGeneratorContext::environmentHasStaticPrivateMethodOrAccessor(uint32_t environment) { return state().root().environment(environment).hasStaticPrivateMethodOrAccessor(); }

JSGenPrivateNames BytecodeGeneratorContext::environmentPrivateNames(uint32_t environment)
{
    auto& s = state();
    auto* privateEnvironment = s.root().environment(environment).privateNameEnvironment();
    if (!privateEnvironment)
        return { 0 };
    s.m_privateNames.append(makeUnique<PrivateNameEnvironment>(*privateEnvironment));
    return { static_cast<uint32_t>(s.m_privateNames.size() - 1) };
}

void BytecodeGeneratorContext::setFunctionMetadataEcmaName(uint32_t functionMetadata, const Identifier& name) { state().root().functionMetadata(functionMetadata).setEcmaName(name.impl()); }

// A class's source: the extent's last character is its closing brace, as the parser's subExpression takes it.
static SourceCode bytecodeGeneratorClassSource(const SourceCode& source, JSParseExtent classSource)
{
    RELEASE_ASSERT(classSource.length <= std::numeric_limits<unsigned>::max() - classSource.start);
    unsigned closeBrace = classSource.start + classSource.length;
    RELEASE_ASSERT(closeBrace < source.provider()->source().length());
    return source.subExpression(classSource.start, closeBrace);
}

void BytecodeGeneratorContext::setFunctionMetadataClassSource(uint32_t functionMetadata, JSParseExtent classSource)
{
    auto& s = state();
    s.root().functionMetadata(functionMetadata).setClassSource(bytecodeGeneratorClassSource(s.source(), classSource));
}

void BytecodeGeneratorContext::setFunctionMetadataNeedsClassFieldInitializer(uint32_t functionMetadata, bool value) { state().root().functionMetadata(functionMetadata).setNeedsClassFieldInitializer(value); }
void BytecodeGeneratorContext::setFunctionMetadataPrivateBrandRequirement(uint32_t functionMetadata, PrivateBrandRequirement requirement) { state().root().functionMetadata(functionMetadata).setPrivateBrandRequirement(requirement); }
SuperBinding BytecodeGeneratorContext::functionMetadataSuperBinding(uint32_t functionMetadata) { return state().root().functionMetadata(functionMetadata).superBinding(); }
uint32_t BytecodeGeneratorContext::propertyNameEnumeratorInitMode() { return JSPropertyNameEnumerator::InitMode; }

void BytecodeGeneratorContext::markIsNestedLexicalScope(JSGenSymbolTable table) { state().symbolTable(table).markIsNestedLexicalScope(); }

bool BytecodeGeneratorContext::tdzLinkChainContains(JSGenTDZLink link, JSGenIdentifierKey identifierKey)
{
    auto* impl = identifierForKey(identifierKey);
    RELEASE_ASSERT(impl);
    for (auto* environment = state().tdzLink(link); environment; environment = environment->parent()) {
        if (environment->contains(impl))
            return true;
    }
    return false;
}

void BytecodeGeneratorContext::setScopeRegister(VirtualRegister scopeRegister) { state().codeBlock().setScopeRegister(scopeRegister); }
unsigned BytecodeGeneratorContext::llintBaselineCalleeSaveSpaceAsVirtualRegisters() { return CodeBlock::llintBaselineCalleeSaveSpaceAsVirtualRegisters(); }

JSGenTDZLink BytecodeGeneratorContext::parentTDZLink() { return { 1 }; }

JSGenTDZLink BytecodeGeneratorContext::takeIdentifierListAsTDZLink(JSGenTDZLink parent)
{
    auto& s = state();
    TDZEnvironment environment;
    for (auto& identifier : std::exchange(s.m_identifierList, { }))
        environment.add(identifier.impl());
    s.m_tdzLinks.append(TDZEnvironmentLink::create(s.vm().m_compactVariableMap->get(environment), s.tdzLink(parent)));
    return { static_cast<uint32_t>(s.m_tdzLinks.size() - 1) };
}

JSGenPrivateNames BytecodeGeneratorContext::parentPrivateNames() { return { 1 }; }

JSGenPrivateNames BytecodeGeneratorContext::createPrivateNames(JSGenPrivateNames copyOf)
{
    auto& s = state();
    auto* original = s.privateNames(copyOf);
    s.m_privateNames.append(original ? makeUnique<PrivateNameEnvironment>(*original) : makeUnique<PrivateNameEnvironment>());
    return { static_cast<uint32_t>(s.m_privateNames.size() - 1) };
}

std::optional<PrivateNameEntry> BytecodeGeneratorContext::privateNamesFind(JSGenPrivateNames names, const Identifier& name)
{
    RELEASE_ASSERT(name.impl());
    auto* environment = state().privateNames(names);
    if (!environment)
        return std::nullopt;
    auto iterator = environment->find(name.impl());
    if (iterator == environment->end())
        return std::nullopt;
    return iterator->value;
}

bool BytecodeGeneratorContext::privateNamesIsEmpty(JSGenPrivateNames names)
{
    auto* environment = state().privateNames(names);
    return !environment || environment->isEmpty();
}

unsigned BytecodeGeneratorContext::privateNamesAddAbsent(JSGenPrivateNames names, JSGenPrivateNames from)
{
    auto& s = state();
    auto* environment = s.privateNames(names);
    RELEASE_ASSERT(environment);
    auto* source = s.privateNames(from);
    if (!source)
        return 0;
    unsigned added = 0;
    for (auto& entry : *source) {
        if (environment->add(entry.key, entry.value).isNewEntry)
            ++added;
    }
    return added;
}

JSGenFunctionExecutable BytecodeGeneratorContext::createFunctionExecutable(uint32_t functionMetadata, UnlinkedFunctionKind kind, ConstructAbility constructAbility, JSParserScriptMode scriptMode, JSGenTDZLink tdz, bool hasParameterNames, JSGenPrivateNames privateNames, DerivedContextType derivedContextType, EvalContextType evalContextType, NeedsClassFieldInitializer needsClassFieldInitializer, PrivateBrandRequirement privateBrandRequirement, bool isBuiltinDefaultClassConstructor)
{
    auto& s = state();
    Vector<Identifier> parameterNames;
    if (hasParameterNames)
        parameterNames = Vector<Identifier>(std::exchange(s.m_identifierList, { }).span());
    std::optional<PrivateNameEnvironment> parentPrivateNames;
    if (auto* environment = s.privateNames(privateNames))
        parentPrivateNames = *environment;
    auto* function = UnlinkedFunctionExecutable::create(s.vm(), s.source(), &s.root().functionMetadata(functionMetadata), kind, constructAbility, InlineAttribute::None, scriptMode, s.tdzLink(tdz), WTF::move(parameterNames), WTF::move(parentPrivateNames), derivedContextType, evalContextType, needsClassFieldInitializer, privateBrandRequirement, isBuiltinDefaultClassConstructor);
    s.m_functions.append(function);
    return { static_cast<uint32_t>(s.m_functions.size() - 1) };
}

Identifier BytecodeGeneratorContext::functionMetadataEcmaName(uint32_t functionMetadata)
{
    auto& s = state();
    return Identifier::fromUid(s.vm(), s.root().functionMetadata(functionMetadata).ecmaName());
}

JSGenFunctionExecutable BytecodeGeneratorContext::createDefaultConstructor(ConstructorKind constructorKind, const Identifier& name, const Identifier& ecmaName, JSParseExtent classSource, NeedsClassFieldInitializer needsClassFieldInitializer, PrivateBrandRequirement privateBrandRequirement)
{
    auto& s = state();
    UnlinkedFunctionExecutable* executable = s.vm().builtinExecutables()->createDefaultConstructor(constructorKind, name.impl(), needsClassFieldInitializer, privateBrandRequirement);
    executable->setEcmaName(ecmaName);
    executable->setClassSource(bytecodeGeneratorClassSource(s.source(), classSource));
    s.m_functions.append(executable);
    return { static_cast<uint32_t>(s.m_functions.size() - 1) };
}

static_assert(!static_cast<uint8_t>(UnlinkedFunctionExecutable::ClassElementDefinition::Kind::FieldWithLiteralPropertyKey));
static_assert(static_cast<uint8_t>(UnlinkedFunctionExecutable::ClassElementDefinition::Kind::FieldWithComputedPropertyKey) == 1);
static_assert(static_cast<uint8_t>(UnlinkedFunctionExecutable::ClassElementDefinition::Kind::FieldWithPrivatePropertyKey) == 2);
static_assert(static_cast<uint8_t>(UnlinkedFunctionExecutable::ClassElementDefinition::Kind::StaticInitializationBlock) == 3);

void BytecodeGeneratorContext::classElementDefinitionAppend(const Identifier& ident, JSTextPosition position, bool hasInitializerPosition, JSTextPosition initializerPosition, uint8_t kind)
{
    using Kind = UnlinkedFunctionExecutable::ClassElementDefinition::Kind;
    RELEASE_ASSERT(kind <= static_cast<uint8_t>(Kind::StaticInitializationBlock));
    state().m_classElementDefinitions.append({ ident, position, hasInitializerPosition ? std::optional<JSTextPosition>(initializerPosition) : std::nullopt, static_cast<Kind>(kind) });
}

JSGenFunctionExecutable BytecodeGeneratorContext::createClassFieldInitializerFunction(UnlinkedFunctionKind kind, JSParserScriptMode scriptMode, JSGenTDZLink tdz, JSGenPrivateNames privateNames, DerivedContextType derivedContextType, SuperBinding superBinding)
{
    auto& s = state();
    std::optional<PrivateNameEnvironment> parentPrivateNameEnvironment;
    if (auto* environment = s.privateNames(privateNames))
        parentPrivateNameEnvironment = *environment;
    SourceParseMode parseMode = SourceParseMode::ClassFieldInitializerMode;
    ConstructAbility constructAbility = ConstructAbility::CannotConstruct;

    FunctionMetadataNode metadata(s.root().arena(), JSTokenLocation(), JSTokenLocation(), 0, 0, 0, ImplementationVisibility::Private, StrictModeLexicallyScopedFeature, ConstructorKind::None, superBinding, 0, parseMode, false);
    metadata.finishParsing(s.source(), nullptr, FunctionMode::MethodDefinition);
    auto* initializer = UnlinkedFunctionExecutable::create(s.vm(), s.source(), &metadata, kind, constructAbility, InlineAttribute::Always, scriptMode, s.tdzLink(tdz), { }, WTF::move(parentPrivateNameEnvironment), derivedContextType, EvalContextType::InstanceFieldEvalContext, NeedsClassFieldInitializer::No, PrivateBrandRequirement::None);
    initializer->setClassElementDefinitions(std::exchange(s.m_classElementDefinitions, { }));
    s.m_functions.append(initializer);
    return { static_cast<uint32_t>(s.m_functions.size() - 1) };
}

void BytecodeGeneratorContext::templateStringAppend(const Identifier& raw, bool hasCooked, const Identifier& cooked)
{
    auto& s = state();
    s.m_templateRawStrings.append(raw.string());
    s.m_templateCookedStrings.append(hasCooked ? std::optional<String>(cooked.string()) : std::nullopt);
}

unsigned BytecodeGeneratorContext::takeTemplateStringsAsConstant(int endOffset)
{
    auto& s = state();
    auto result = s.m_templateObjectDescriptors.add(TemplateObjectDescriptor::create(std::exchange(s.m_templateRawStrings, { }), std::exchange(s.m_templateCookedStrings, { })));
    auto* descriptor = s.m_templateDescriptors.ensure(endOffset, [&] {
        return JSTemplateObjectDescriptor::create(s.vm(), result.iterator->copyRef(), endOffset);
    }).iterator->value;
    return s.codeBlock().addConstant(descriptor);
}

void bytecodeGeneratorSetYieldPoint(BytecodeGeneratorContext& context, unsigned yield, unsigned instructionOffset)
{
    auto& s = context.state();
    RELEASE_ASSERT(instructionOffset < s.writer().size());
    if (yield >= s.m_yieldPoints.size()) {
        size_t oldSize = s.m_yieldPoints.size();
        s.m_yieldPoints.grow(static_cast<size_t>(yield) + 1);
        std::ranges::fill(s.m_yieldPoints.mutableSpan().subspan(oldSize), 0u);
    }
    s.m_yieldPoints[yield] = instructionOffset;
}

// GA1: BytecodeGeneratorification's GeneratorLivenessAnalysis, over yield points the Swift recorded.
void BytecodeGeneratorContext::computeGeneratorLiveness(unsigned yieldCount)
{
    auto& s = state();
    RELEASE_ASSERT(yieldCount == s.m_yieldPoints.size());
    // BytecodeGraph and the liveness decode the whole stream, and each yield point's instruction: every instruction is
    // whole, and every yield point is the start of one.
    FastBitVector instructionStarts;
    instructionStarts.resize(s.writer().size());
    for (unsigned offset = 0, end = s.writer().size(); offset < end;) {
        instructionStarts.at(offset) = true;
        offset += wholeInstructionLength(s.writer(), offset, end);
    }
    for (unsigned point : s.m_yieldPoints)
        RELEASE_ASSERT(point < instructionStarts.numBits() && instructionStarts.at(point));
    BytecodeGraph graph(&s.codeBlock(), s.writer());
    BytecodeLivenessPropagation propagation;
    propagation.runLivenessFixpoint(&s.codeBlock(), s.writer(), graph);
    s.m_yieldLiveness.clear();
    for (unsigned point : s.m_yieldPoints)
        s.m_yieldLiveness.append(propagation.getLivenessInfoAtInstruction(&s.codeBlock(), s.writer(), graph, BytecodeIndex(s.writer().at(point).next().offset())));

    // The slots each save writes: its live locals, and the slots an earlier save may have filled beyond them, bounded by
    // a forward pass over the bytecode CFG, including exception edges.
    s.m_yieldSlotCounts.clear();
    s.m_yieldSlotCounts.fill(0, yieldCount);
    s.m_liveLocalsBitVectorIndices.clear();
    Vector<unsigned> slotsInUseAtHead;
    slotsInUseAtHead.fill(0, graph.size());

    Vector<unsigned> worklist;
    FastBitVector inWorklist(graph.size());
    auto enqueue = [&](unsigned blockIndex) {
        if (inWorklist[blockIndex])
            return;
        inWorklist[blockIndex] = true;
        worklist.append(blockIndex);
    };
    auto merge = [&](unsigned blockIndex, unsigned slotsInUse) {
        if (slotsInUseAtHead[blockIndex] >= slotsInUse)
            return;
        slotsInUseAtHead[blockIndex] = slotsInUse;
        enqueue(blockIndex);
    };

    // Only a yield puts slots in use, so nothing changes until we propagate from the blocks that have one.
    for (unsigned point : s.m_yieldPoints) {
        auto* block = graph.findBasicBlockForBytecodeOffset(point);
        RELEASE_ASSERT(block);
        enqueue(block->index());
    }

    while (!worklist.isEmpty()) {
        unsigned blockIndex = worklist.takeLast();
        inWorklist[blockIndex] = false;

        JSBytecodeBasicBlock& block = graph[blockIndex];
        unsigned slotsInUse = slotsInUseAtHead[blockIndex];
        unsigned cursor = 0;
        for (uint8_t delta : block.delta()) {
            auto instruction = s.writer().at(block.leaderOffset() + cursor);
            cursor += delta;
            if (auto* handler = s.codeBlock().handlerForBytecodeIndex(BytecodeIndex(instruction.offset()))) {
                auto* targetBlock = graph.findBasicBlockWithLeaderOffset(handler->target);
                RELEASE_ASSERT(targetBlock);
                merge(targetBlock->index(), slotsInUse);
            }
            if (instruction->is<OpYield>()) {
                unsigned yield = instruction->as<OpYield>().m_yieldPoint;
                unsigned liveLocals = s.m_yieldLiveness[yield].bitCount();
                s.m_yieldSlotCounts[yield] = std::max(slotsInUse, liveLocals);
                slotsInUse = liveLocals;
            }
        }
        for (unsigned successor : block.successors())
            merge(successor, slotsInUse);
    }
}

unsigned BytecodeGeneratorContext::liveLocalCount(unsigned yield) { return state().m_yieldLiveness[yield].bitCount(); }

unsigned BytecodeGeneratorContext::generatorSlotCount(unsigned yield) { return state().m_yieldSlotCounts[yield]; }

unsigned BytecodeGeneratorContext::addLiveLocalsBitVector(unsigned yield)
{
    auto& s = state();
    BitVector liveness(s.m_yieldLiveness[yield]);
    return s.m_liveLocalsBitVectorIndices.ensure(liveness, [&] {
        return s.codeBlock().addBitVector(BitVector(liveness));
    }).iterator->value;
}

unsigned BytecodeGeneratorContext::instructionLength(unsigned offset)
{
    auto& writer = state().writer();
    RELEASE_ASSERT(offset < writer.size());
    return wholeInstructionLength(writer, offset, writer.size());
}

unsigned BytecodeGeneratorContext::symbolTableScopeSize(JSGenSymbolTable handle) { return state().symbolTable(handle).scopeSize(); }

void BytecodeGeneratorContext::symbolTableDidUseScopeOffset(JSGenSymbolTable handle, unsigned offset)
{
    // An invalid offset would make the table's scope size wrap to zero.
    RELEASE_ASSERT(offset != ScopeOffset::invalidOffset);
    state().symbolTable(handle).didUseScopeOffset(ScopeOffset(offset));
}

JSGenCodeBlockTraits BytecodeGeneratorContext::codeBlockTraits()
{
    auto& s = state();
    auto& codeBlock = s.codeBlock();
    // What the generator does not forward is the unlinked code block's.
    auto& unlinkedCodeBlock = *codeBlock.codeBlock();
    return {
        unlinkedCodeBlock.codeType(), codeBlock.isConstructor(), codeBlock.isArrowFunction(), codeBlock.isClassContext(),
        codeBlock.privateBrandRequirement(), codeBlock.constructorKind(), codeBlock.superBinding(), codeBlock.scriptMode(),
        codeBlock.needsClassFieldInitializer(), codeBlock.parseMode(), codeBlock.evalContextType(),
        unlinkedCodeBlock.isBuiltinFunction(), unlinkedCodeBlock.isBuiltinDefaultClassConstructor(),
        codeBlock.isArrowFunctionContext(), codeBlock.derivedContextType(),
        s.codeGenerationMode.contains(CodeGenerationMode::TypeProfiler),
        s.codeGenerationMode.contains(CodeGenerationMode::ControlFlowProfiler),
        s.codeGenerationMode.contains(CodeGenerationMode::Debugger),
    };
}

void BytecodeGeneratorContext::setThisRegister(VirtualRegister thisRegister) { state().codeBlock().setThisRegister(thisRegister); }

void BytecodeGeneratorContext::dumpBytecodesForGeneratorification(bool after)
{
    auto& s = state();
    dataLogLn(after ? "Bytecodes after generatorification" : "Bytecodes before generatorification");
    CodeBlockBytecodeDumper<UnlinkedCodeBlockGenerator>::dumpBlock(&s.codeBlock(), s.writer(), WTF::dataFile());
}

std::optional<unsigned> BytecodeGeneratorContext::wrapperFunctionParameterNamesSnapshot()
{
    auto& s = state();
    if (!s.m_generatorOrAsyncWrapperFunctionParameterNames)
        return std::nullopt;
    s.m_snapshotNames.clear();
    for (auto& name : *s.m_generatorOrAsyncWrapperFunctionParameterNames)
        s.m_snapshotNames.append(name.impl());
    return s.m_snapshotNames.size();
}

// G10: ForInContext::finalize's scan, whether any instruction in [start, end) defines the local.
bool BytecodeGeneratorContext::rangeDefinesLocal(unsigned start, unsigned end, VirtualRegister local)
{
    auto& s = state();
    RELEASE_ASSERT(start <= end && end <= s.writer().size());
    bool escaped = false;
    for (unsigned offset = start; !escaped && offset < end;) {
        unsigned length = wholeInstructionLength(s.writer(), offset, end);
        auto instruction = s.writer().at(offset);
        for (Checkpoint checkpoint = instruction->numberOfCheckpoints(); checkpoint--;) {
            computeDefsForBytecodeIndex(&s.codeBlock(), instruction.ptr(), checkpoint, [&](VirtualRegister operand) {
                if (local == operand)
                    escaped = true;
            });
        }
        offset += length;
    }
    return escaped;
}

static int32_t remapOffset(std::span<const BytecodeOffsetRemap> steps, int32_t offset)
{
    auto step = std::upper_bound(steps.begin(), steps.end(), offset, [](int32_t value, const BytecodeOffsetRemap& step) {
        return value < static_cast<int32_t>(step.offset);
    });
    if (step == steps.begin())
        return offset;
    --step;
    return offset + (static_cast<int32_t>(step->offset) == offset ? step->deltaAt : step->deltaPast);
}

// GA2 + GA3, as BytecodeRewriter::adjustJumpTargets and UnlinkedCodeBlockGenerator::applyModification did; the Swift
// rewriter then writes the new bytes with bytecodeGeneratorRewriteStream.
void bytecodeGeneratorRemapOffsets(BytecodeGeneratorContext& context, std::span<const BytecodeOffsetRemap> steps NOESCAPE)
{
    auto& s = context.state();
    for (size_t i = 1; i < steps.size(); ++i)
        RELEASE_ASSERT(steps[i - 1].offset < steps[i].offset);
    s.m_rewriteOffsets.clear();
    for (auto& step : steps)
        s.m_rewriteOffsets.append(step.offset);
    auto* codeBlock = &s.codeBlock();
    auto outOfLineJumpTargets = codeBlock->replaceOutOfLineJumpTargets();
    // Every instruction is whole, and every step's offset is an instruction start or the end of the stream: the steps
    // are ascending, so a step inside an instruction is past the last start at the next one.
    size_t step = 0;
    unsigned end = s.writer().size();
    for (JSInstructionStream::Offset i = 0; i < end;) {
        RELEASE_ASSERT(step == steps.size() || steps[step].offset >= i);
        if (step < steps.size() && steps[step].offset == i)
            ++step;
        unsigned length = wholeInstructionLength(s.writer(), i, end);
        auto instruction = s.writer().ref(i);
        int32_t from = remapOffset(steps, i);
        updateStoredJumpTargetsForInstruction(codeBlock, from - static_cast<int32_t>(i), instruction, [&](int32_t relativeOffset) {
            return remapOffset(steps, i + relativeOffset) - from;
        }, outOfLineJumpTargets);
        i += length;
    }
    RELEASE_ASSERT(step == steps.size() || (step + 1 == steps.size() && steps[step].offset == end));
    Vector<unsigned> labelPoints = s.m_rewriteOffsets;
    codeBlock->applyOffsetRemap(WTF::move(labelPoints), [&](int32_t offset) {
        return remapOffset(steps, offset);
    });
}

void bytecodeGeneratorRewriteStream(BytecodeGeneratorContext& context, std::span<const BytecodeStreamEdit> edits NOESCAPE, std::span<const uint8_t> fragments NOESCAPE)
{
    auto& s = context.state();
    auto& writer = s.writer();
    auto old = writer.m_instructions.span();
    RELEASE_ASSERT(writer.position() == old.size());
    s.m_rewriteBuffer.shrink(0);
    size_t copied = 0;
    size_t step = 0;
    for (auto& edit : edits) {
        // The offset is one the remap checked, not inside what the edit before it removed; what is removed is whole
        // instructions, and so is what is inserted.
        while (step < s.m_rewriteOffsets.size() && s.m_rewriteOffsets[step] < edit.offset)
            ++step;
        RELEASE_ASSERT(step < s.m_rewriteOffsets.size() && s.m_rewriteOffsets[step] == edit.offset && copied <= edit.offset && edit.removeLength <= old.size() - edit.offset && edit.fragmentStart <= fragments.size() && edit.fragmentLength <= fragments.size() - edit.fragmentStart);
        for (unsigned removed = 0; removed < edit.removeLength;)
            removed += wholeInstructionLength(writer, edit.offset + removed, edit.offset + edit.removeLength);
        auto bytes = fragments.subspan(edit.fragmentStart, edit.fragmentLength);
        for (size_t inserted = 0; inserted < bytes.size();) {
            size_t length = bytecodeGeneratorInstructionLength(bytes.subspan(inserted));
            RELEASE_ASSERT(length);
            inserted += length;
        }
        s.m_rewriteBuffer.append(old.subspan(copied, edit.offset - copied));
        s.m_rewriteBuffer.append(bytes);
        copied = edit.offset + edit.removeLength;
    }
    s.m_rewriteBuffer.append(old.subspan(copied));
    writer.m_instructions.swap(s.m_rewriteBuffer);
    writer.seek(writer.m_instructions.size());
    s.m_rewriteOffsets.clear();
    s.m_instructionStartsMoved = true;
}

void bytecodeGeneratorOverwriteInstruction(BytecodeGeneratorContext& context, unsigned offset, std::span<const uint8_t> bytes NOESCAPE)
{
    auto& s = context.state();
    auto& writer = s.writer();
    s.recordInstructionStartsIfMoved();
    RELEASE_ASSERT(offset < writer.size() && s.isInstructionStart(offset));
    RELEASE_ASSERT(wholeInstructionLength(writer, offset, writer.size()) == bytes.size());
    // The instruction's bytes hold no other start; the new ones are the starts of whole instructions that end with it.
    unsigned lastStart = s.m_lastInstructionStart;
    for (size_t start = 0; start < bytes.size();) {
        size_t length = bytecodeGeneratorInstructionLength(bytes.subspan(start));
        RELEASE_ASSERT(length);
        s.recordInstructionStart(offset + start);
        if (offset == s.m_lastInstructionStart && start + length == bytes.size())
            lastStart = static_cast<unsigned>(offset + start);
        start += length;
    }
    s.m_lastInstructionStart = lastStart;
    memcpySpan(writer.m_instructions.mutableSpan().subspan(offset, bytes.size()), bytes);
}

// H1: RegExpNode::emitBytecode's literal.
std::optional<JSGenValue> BytecodeGeneratorContext::makeRegExp(const Identifier& pattern, const Identifier& flagsString, Identifier& errorMessage)
{
    auto& s = state();
    auto flags = Yarr::parseFlags(flagsString.string());
    RELEASE_ASSERT(flags);
    RegExp* regExp = RegExp::create(s.vm(), pattern.string(), flags.value());
    if (regExp->isValid()) {
        regExp->setIsComingFromLiteral();
        return JSGenValue(JSValue(regExp));
    }
    errorMessage = Identifier::fromUid(s.vm(), s.root().arena().identifierArena().makeIdentifier(s.vm(), regExp->errorMessage().span8()));
    return std::nullopt;
}

void BytecodeGeneratorContext::constantArrayAppend(JSGenValue value) { state().m_constantArray.append(value.value()); }

// H2: ArrayNode::emitBytecode's copy-on-write array (emitNewArrayBufferWithConstants); the constants are the values Swift
// appended, strings already the VM's canonical ones.
unsigned BytecodeGeneratorContext::takeConstantArrayAsConstant(IndexingType recommendedIndexingType, bool allDenseStrings)
{
    auto& s = state();
    VM& vm = s.vm();
    ASSERT(vm.heap.isDeferred());
    auto constantArray = std::exchange(s.m_constantArray, { });
    std::span<const JSValue> constants = constantArray.span();

    RELEASE_ASSERT(recommendedIndexingType == CopyOnWriteArrayWithInt32
        || recommendedIndexingType == CopyOnWriteArrayWithDouble
        || recommendedIndexingType == CopyOnWriteArrayWithContiguous);
    RELEASE_ASSERT(constants.size() <= std::numeric_limits<unsigned>::max());

    Structure* cellButterflyStructure = allDenseStrings ? vm.cellButterflyOnlyAtomStringsStructure.get() : vm.cellButterflyStructure(recommendedIndexingType);
    auto* array = JSCellButterfly::tryCreate(vm, cellButterflyStructure, static_cast<unsigned>(constants.size()));
    RELEASE_ASSERT(array);
    RELEASE_ASSERT(constants.size() <= array->vectorLength());

    if (hasInt32(array->indexingType()) || hasContiguous(array->indexingType())) {
        auto elements = unsafeMakeSpan(std::bit_cast<EncodedJSValue*>(array->toButterfly()->contiguous().data()), constants.size());
        auto encodedConstants = spanReinterpretCast<const EncodedJSValue>(constants);
        if (hasInt32(array->indexingType())) {
            for (JSValue value : constants)
                RELEASE_ASSERT(value.isInt32());
            memcpySpan(elements, encodedConstants);
        } else {
            if (allDenseStrings) {
                for (JSValue value : constants)
                    RELEASE_ASSERT(value.isString() && !asString(value)->isRope());
            }
            gcSafeMemcpySpan(elements, encodedConstants);
            vm.writeBarrier(array);
        }
    } else {
        RELEASE_ASSERT(hasDouble(array->indexingType()));
        for (unsigned index = 0; index < constants.size(); ++index) {
            JSValue value = constants[index];
            RELEASE_ASSERT(value.isNumber() && !std::isnan(value.asNumber()));
            array->setIndex(vm, index, value);
        }
    }
    return s.codeBlock().addConstant(array);
}

// H4: builtinNames().lookUpPrivateName, as an identifier of the parse's arena; the empty identifier if there is none.
Identifier BytecodeGeneratorContext::privateNameIdentifier(const Identifier& publicName)
{
    auto& s = state();
    auto* symbol = s.vm().propertyNames->builtinNames().lookUpPrivateName(publicName);
    return symbol ? Identifier::fromUid(s.vm(), s.root().arena().identifierArena().makeIdentifier(s.vm(), symbol)) : s.vm().propertyNames->emptyIdentifier;
}


// H5 and G12: the registry's name##Value constants.
JSGenValue BytecodeGeneratorContext::intrinsicConstantValue(BytecodeIntrinsicID intrinsic)
{
    VM& vm = state().vm();
    auto& registry = vm.bytecodeIntrinsicRegistry();
    switch (intrinsic) {
#define JSC_BYTECODE_INTRINSIC_CONSTANT_VALUE(constant) \
    case BytecodeIntrinsicID::constant##Intrinsic: \
        return JSGenValue(registry.constant##Value(vm));
        JSC_COMMON_BYTECODE_INTRINSIC_CONSTANTS_EACH_NAME(JSC_BYTECODE_INTRINSIC_CONSTANT_VALUE)
#undef JSC_BYTECODE_INTRINSIC_CONSTANT_VALUE
    default:
        break;
    }
    RELEASE_ASSERT_NOT_REACHED();
}

unsigned BytecodeGeneratorContext::internalFieldIndex(JSGenInternalField field)
{
    switch (field) {
    case JSGenInternalField::GeneratorState: return static_cast<unsigned>(JSGenerator::Field::State);
    case JSGenInternalField::GeneratorNext: return static_cast<unsigned>(JSGenerator::Field::Next);
    case JSGenInternalField::GeneratorThis: return static_cast<unsigned>(JSGenerator::Field::This);
    case JSGenInternalField::GeneratorFrame: return static_cast<unsigned>(JSGenerator::Field::Frame);
    case JSGenInternalField::IteratorHelperGenerator: return static_cast<unsigned>(JSIteratorHelper::Field::Generator);
    case JSGenInternalField::IteratorHelperUnderlyingIterator: return static_cast<unsigned>(JSIteratorHelper::Field::UnderlyingIterator);
    case JSGenInternalField::ArrayIteratorIndex: return static_cast<unsigned>(JSArrayIterator::Field::Index);
    case JSGenInternalField::ArrayIteratorIteratedObject: return static_cast<unsigned>(JSArrayIterator::Field::IteratedObject);
    case JSGenInternalField::ArrayIteratorKind: return static_cast<unsigned>(JSArrayIterator::Field::Kind);
    case JSGenInternalField::ProxyTarget: return static_cast<unsigned>(ProxyObject::Field::Target);
    case JSGenInternalField::ProxyHandler: return static_cast<unsigned>(ProxyObject::Field::Handler);
    case JSGenInternalField::WrapForValidIteratorIteratedIterator: return static_cast<unsigned>(JSWrapForValidIterator::Field::IteratedIterator);
    case JSGenInternalField::WrapForValidIteratorIteratedNextMethod: return static_cast<unsigned>(JSWrapForValidIterator::Field::IteratedNextMethod);
    case JSGenInternalField::DisposableStackState: return static_cast<unsigned>(JSDisposableStack::Field::State);
    case JSGenInternalField::DisposableStackCapability: return static_cast<unsigned>(JSDisposableStack::Field::Capability);
    case JSGenInternalField::AsyncDisposableStackState: return static_cast<unsigned>(JSAsyncDisposableStack::Field::State);
    case JSGenInternalField::AsyncDisposableStackCapability: return static_cast<unsigned>(JSAsyncDisposableStack::Field::Capability);
    case JSGenInternalField::AsyncFunctionGeneratorContext: return static_cast<unsigned>(JSAsyncFunctionGenerator::Field::Context);
    case JSGenInternalField::ModuleRecordFrame: return static_cast<unsigned>(AbstractModuleRecord::Field::Frame);
    case JSGenInternalField::AsyncGeneratorNext: return static_cast<unsigned>(JSAsyncGenerator::Field::Next);
    case JSGenInternalField::AsyncGeneratorThis: return static_cast<unsigned>(JSAsyncGenerator::Field::This);
    case JSGenInternalField::ModuleRecordState: return static_cast<unsigned>(AbstractModuleRecord::Field::State);
    }
    RELEASE_ASSERT_NOT_REACHED();
}

bool BytecodeGeneratorContext::isSafeToRecurse() { return state().vm().isSafeToRecurse(); }

JSGenOptions BytecodeGeneratorContext::options()
{
    return {
        Options::switchJumpTableAmountThreshold(),
        Options::dumpBytecodesBeforeGeneratorification(),
        Options::alwaysUseShadowChicken(),
        Options::validateBytecode(),
        Options::useTailCalls(),
        Options::optimizeRecursiveTailCalls(),
        Options::useImportText(),
        Options::useCSSModuleScripts(),
    };
}

uint64_t BytecodeGeneratorContext::speculationFromString(const Identifier& name) { return JSC::speculationFromString(name.string()); }
uint32_t BytecodeGeneratorContext::proxyGetAndSetTrapsValidationFlags() { return Structure::s_hasNonConfigurableReadOnlyOrGetterSetterPropertiesBits; }
uint32_t BytecodeGeneratorContext::proxyTrapsExceptGetAndSetValidationFlags() { return Structure::s_hasNonConfigurablePropertiesBits | Structure::s_didPreventExtensionsBits; }
std::optional<uint32_t> BytecodeGeneratorContext::parseIndex(const Identifier& name) { return JSC::parseIndex(name); }

Identifier BytecodeGeneratorContext::identifierFromASCII(const std::string& string) { return Identifier::fromString(state().vm(), String::fromLatin1(string.c_str())); }

char16_t BytecodeGeneratorContext::singleCharacter(const Identifier& clause)
{
    RELEASE_ASSERT(clause.length() == 1);
    return clause.impl()->at(0);
}

std::optional<Identifier> BytecodeGeneratorContext::derivedConstructorReturnTypeErrorMessage(const Identifier& className)
{
    if (!className.string() || className.string().isEmpty())
        return std::nullopt;
    auto message = tryMakeString("Cannot return a non-object type in the constructor of a derived class "_s, className.string(), "."_s);
    if (!message) [[unlikely]]
        return std::nullopt;
    return Identifier::fromString(state().vm(), message);
}

// The generate entries: the VM's state under DeferGC, the Swift generator over it, and its outcome as a ParserError.
// A generation nested in another (the VM's state in use) gets a state of its own. The state is cleared before DeferGC
// ends, so the cells it held are the code block's by then, as when the state was destroyed there. The Swift finalizes the code block before it returns, so an OutOfMemory outcome leaves the block finalized.
template<typename Root, typename CodeBlock>
static ParserError generateBytecode(VM& vm, ParsedRoot<Root>& root, const SourceCode& source, CodeBlock* codeBlock, OptionSet<CodeGenerationMode> codeGenerationMode, const RefPtr<TDZEnvironmentLink>& parentScopeTDZVariables, const FixedVector<Identifier>* generatorOrAsyncWrapperFunctionParameterNames, const PrivateNameEnvironment* privateNameEnvironment)
{
    MonotonicTime before;
    if (Options::reportBytecodeCompileTimes()) [[unlikely]]
        before = MonotonicTime::now();

    DeferGC deferGC(vm);
    if (!vm.bytecodeGeneratorContextState) [[unlikely]]
        vm.bytecodeGeneratorContextState = makeUnique<BytecodeGeneratorContextState>(vm);
    std::unique_ptr<BytecodeGeneratorContextState> nestedState;
    auto* statePointer = vm.bytecodeGeneratorContextState.get();
    if (statePointer->isInUse()) [[unlikely]] {
        nestedState = makeUnique<BytecodeGeneratorContextState>(vm);
        statePointer = nestedState.get();
    }
    auto& state = *statePointer;
    state.begin(root.storage(), source, codeBlock, parentScopeTDZVariables, generatorOrAsyncWrapperFunctionParameterNames, privateNameEnvironment);
    auto clearState = makeScopeExit([&] {
        state.clear();
    });
    state.codeGenerationMode = codeGenerationMode;
    JSGenOutcome outcome = JSCSwift::generateBytecode(static_cast<BytecodeGeneratorContext&>(state), root.handle());
    ParserError result = outcome == JSGenOutcome::Generated ? ParserError(ParserError::ErrorNone) : ParserError(ParserError::OutOfMemory);

    if (Options::reportBytecodeCompileTimes()) [[unlikely]] {
        MonotonicTime after = MonotonicTime::now();
        dataLogLn(result.isValid() ? "Failed to compile #" : "Compiled #", CodeBlockHash(source, codeBlock->isConstructor() ? CodeSpecializationKind::CodeForConstruct : CodeSpecializationKind::CodeForCall), " into bytecode ", result.isValid() ? 0 : codeBlock->instructionsSize(), " instructions in ", (after - before).milliseconds(), " ms.");
    }
    return result;
}

ParserError generateProgramBytecode(VM& vm, ParsedRoot<ProgramNode>& root, const SourceCode& source, UnlinkedProgramCodeBlock* codeBlock, OptionSet<CodeGenerationMode> codeGenerationMode, const RefPtr<TDZEnvironmentLink>& parentScopeTDZVariables, const PrivateNameEnvironment* privateNameEnvironment)
{
    return generateBytecode(vm, root, source, codeBlock, codeGenerationMode, parentScopeTDZVariables, nullptr, privateNameEnvironment);
}

ParserError generateEvalBytecode(VM& vm, ParsedRoot<EvalNode>& root, const SourceCode& source, UnlinkedEvalCodeBlock* codeBlock, OptionSet<CodeGenerationMode> codeGenerationMode, const RefPtr<TDZEnvironmentLink>& parentScopeTDZVariables, const PrivateNameEnvironment* privateNameEnvironment)
{
    return generateBytecode(vm, root, source, codeBlock, codeGenerationMode, parentScopeTDZVariables, nullptr, privateNameEnvironment);
}

ParserError generateModuleProgramBytecode(VM& vm, ParsedRoot<ModuleProgramNode>& root, const SourceCode& source, UnlinkedModuleProgramCodeBlock* codeBlock, OptionSet<CodeGenerationMode> codeGenerationMode, const RefPtr<TDZEnvironmentLink>& parentScopeTDZVariables, const PrivateNameEnvironment* privateNameEnvironment)
{
    return generateBytecode(vm, root, source, codeBlock, codeGenerationMode, parentScopeTDZVariables, nullptr, privateNameEnvironment);
}

ParserError generateFunctionBytecode(VM& vm, ParsedRoot<FunctionNode>& root, const SourceCode& source, UnlinkedFunctionCodeBlock* codeBlock, OptionSet<CodeGenerationMode> codeGenerationMode, const RefPtr<TDZEnvironmentLink>& parentScopeTDZVariables, const FixedVector<Identifier>* generatorOrAsyncWrapperFunctionParameterNames, const PrivateNameEnvironment* privateNameEnvironment)
{
    return generateBytecode(vm, root, source, codeBlock, codeGenerationMode, parentScopeTDZVariables, generatorOrAsyncWrapperFunctionParameterNames, privateNameEnvironment);
}

} // namespace JSC
