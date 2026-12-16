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

#include "BytecodeIntrinsicRegistry.h"
#include "DefinePropertyAttributes.h"
#include "HandlerInfo.h"
#include "InstructionStream.h"
#include "LinkTimeConstant.h"
#include "ParsedRoot.h"
#include "ParserSwiftTypes.h"
#include "PrivateFieldPutKind.h"
#include "PutByIdFlags.h"
#include "StackAlignment.h"
#include "Strong.h"
#include "SymbolTable.h"
#include "SymbolTableOrScopeDepth.h"
#include "TemplateObjectDescriptor.h"
#include "UnlinkedCodeBlockGenerator.h"
#include "UnlinkedMetadataTable.h"
#include "VariableEnvironment.h"
#include <wtf/FastBitVector.h>
#include <wtf/StdLibExtras.h>
#include <wtf/TriState.h>
#include <wtf/text/WTFString.h>

namespace JSC {

class JSTemplateObjectDescriptor;
class UnlinkedEvalCodeBlock;
class UnlinkedFunctionCodeBlock;
class UnlinkedModuleProgramCodeBlock;
class UnlinkedProgramCodeBlock;

// The generate entries: each builds a BytecodeGeneratorContextState on its stack, under DeferGC, and passes it inout
// to the Swift generator with the root's handle. They replace BytecodeGenerator::generate<Node, UnlinkedCodeBlock>.
ParserError generateProgramBytecode(VM&, ParsedRoot<ProgramNode>&, const SourceCode&, UnlinkedProgramCodeBlock*, OptionSet<CodeGenerationMode>, const RefPtr<TDZEnvironmentLink>& parentScopeTDZVariables, const PrivateNameEnvironment*);
ParserError generateEvalBytecode(VM&, ParsedRoot<EvalNode>&, const SourceCode&, UnlinkedEvalCodeBlock*, OptionSet<CodeGenerationMode>, const RefPtr<TDZEnvironmentLink>& parentScopeTDZVariables, const PrivateNameEnvironment*);
ParserError generateModuleProgramBytecode(VM&, ParsedRoot<ModuleProgramNode>&, const SourceCode&, UnlinkedModuleProgramCodeBlock*, OptionSet<CodeGenerationMode>, const RefPtr<TDZEnvironmentLink>& parentScopeTDZVariables, const PrivateNameEnvironment*);
ParserError generateFunctionBytecode(VM&, ParsedRoot<FunctionNode>&, const SourceCode&, UnlinkedFunctionCodeBlock*, OptionSet<CodeGenerationMode>, const RefPtr<TDZEnvironmentLink>& parentScopeTDZVariables, const FixedVector<Identifier>* generatorOrAsyncWrapperFunctionParameterNames, const PrivateNameEnvironment*);

class BytecodeGeneratorContext;

// A JavaScript value the generator loads as a constant or folds. Only the context's members make one, so the Swift code
// never writes a cell-shaped bit pattern that a member would then dereference or store where the GC scans. Swift reads the
// bits (a map key) and copies a value it was given. A cell's bits are valid only under the generate entry's DeferGC and
// on its VM, so the value is not Sendable: no shared state can keep one past the call.
class __attribute__((swift_attr("~Sendable"))) JSGenValue {
public:
    EncodedJSValue bits() const { return m_bits; }
    bool isEmpty() const { return !m_bits; }

private:
    friend class BytecodeGeneratorContext;
    explicit JSGenValue(EncodedJSValue bits)
        : m_bits(bits)
    {
    }
    explicit JSGenValue(JSValue value)
        : m_bits(JSValue::encode(value))
    {
    }
    JSValue value() const { return JSValue::decode(m_bits); }

    EncodedJSValue m_bits;
};
static_assert(std::is_trivially_copyable_v<JSGenValue> && sizeof(JSGenValue) == sizeof(EncodedJSValue));

// Handles into the context's tables. Index 0 of each is null.
#define JSC_BYTECODE_GENERATOR_HANDLE(name) struct name { uint32_t index { 0 }; };
JSC_BYTECODE_GENERATOR_HANDLE(JSGenSymbolTable)
JSC_BYTECODE_GENERATOR_HANDLE(JSGenTDZLink)
JSC_BYTECODE_GENERATOR_HANDLE(JSGenPrivateNames)
JSC_BYTECODE_GENERATOR_HANDLE(JSGenFunctionExecutable)
JSC_BYTECODE_GENERATOR_HANDLE(JSGenTemplateObject)
#undef JSC_BYTECODE_GENERATOR_HANDLE

// One step of an offset remap the Swift rewriter computes (BytecodeRewriter's insertions, cumulated): an original offset
// x maps to x + deltaAt when x == offset, and to x + deltaPast when x lies after offset and before the next step.
struct BytecodeOffsetRemap {
    unsigned offset;
    int deltaAt;
    int deltaPast;
};

// One edit of a stream rewrite at a step's offset: fragment bytes inserted there, or whole instructions removed.
struct BytecodeStreamEdit {
    unsigned offset;
    unsigned removeLength;
    unsigned fragmentStart;
    unsigned fragmentLength;
};

// SymbolTable::ScopeType: SymbolTable is a cell class, which stays out of the Swift module (the .cpp checks the values).
enum class JSGenScopeType : uint8_t { VarScope, GlobalLexicalScope, LexicalScope, CatchScope, CatchScopeWithSimpleParameter, FunctionNameScope };

// What resolveVariable finds: the lexical scope stack level whose symbol table holds the name, its entry and the table's
// scope type, or level -1 when a with scope or the bottom of the stack comes first (dynamic resolution).
struct JSGenResolvedVariable {
    int32_t level { -1 };
    SymbolTableEntry::Fast entry;
    JSGenScopeType scopeType { JSGenScopeType::VarScope };
};

// The cell-class constants the codegen needs.
// FIXME: Use the cell classes' own constants when Swift imports JSC's cell classes, which it drops (not copyable or movable).
enum class JSGenInternalField : uint8_t {
    GeneratorState, GeneratorNext, GeneratorThis, GeneratorFrame,
    IteratorHelperGenerator, IteratorHelperUnderlyingIterator,
    ArrayIteratorIndex, ArrayIteratorIteratedObject, ArrayIteratorKind,
    ProxyTarget, ProxyHandler,
    WrapForValidIteratorIteratedIterator, WrapForValidIteratorIteratedNextMethod,
    DisposableStackState, DisposableStackCapability, AsyncDisposableStackState, AsyncDisposableStackCapability,
    AsyncFunctionGeneratorContext, ModuleRecordFrame,
    AsyncGeneratorNext, AsyncGeneratorThis,
    ModuleRecordState,
};

// JSGenerator's argument registers and resume modes, and JSAsyncGenerator's suspend reasons, which the Swift generator emits as numbers; JSGenerator.h, a cell's
// header, stays out of the Swift module (the .cpp checks the values).
enum class JSGenGeneratorArgument : int32_t { ThisValue, Generator, State, Value, ResumeMode, Frame };
enum class JSGenGeneratorResumeMode : int32_t { NormalMode, ReturnMode, ThrowMode };
enum class JSGenAsyncGeneratorSuspendReason : int32_t { Await, Yield, YieldNoAwait };
// The JSGenerator states the generator stores (JSGenerator::State).
enum class JSGenGeneratorState : int32_t { Init = 0, Executing = -2 };

// What a constant register's string is, for the generator's peepholes.
// FIXME: Read the JSString when Swift imports it, which it drops (a cell, not copyable or movable).
enum class JSGenConstantString : uint8_t { NotString, Empty, U, Undefined, Boolean, Number, String, Symbol, BigInt, Object, Function, Other };

// The VM's property names the generator compares or loads.
enum class JSGenCommonIdentifier : uint8_t {
    Length, InstanceFieldInitializerPrivateName, PrivateBrandPrivateName, PrivateClassBrandPrivateName,
    Object, ObjectPrivateName, Array, ArrayPrivateName, ThisPrivateName, NewTargetLocalPrivateName, DerivedConstructorPrivateName,
    Name, Arguments, EmptyIdentifier,
    Eval, HomeObjectPrivateName, GetPrivateName, SetPrivateName, CallPublicName, AssertPrivateName,
    UnderscoreProto, HasOwnProperty, Construct, ApplyPublicName, Prototype, Constructor,
};

// An identifier key (D1): the uniqued string's address, which the generator compares and hashes, and a handle naming
// where the context holds the string, which the members taking a key read it from (never from the address): a 2-bit
// source (JSGenIdentifierKeySource) and a 30-bit index into that source's table. One string can reach the generator
// from more than one source, so two keys are the same name exactly when their addresses are equal. The context keeps
// every string it made a key for referenced while it lives, so no other string can take that address meanwhile.
struct JSGenIdentifierKey {
    uintptr_t address { 0 };
    uint32_t handle { 0 };
};

// Where a key's string is: none (a null identifier), the parsed root's identifier table, the context's table of the
// VM's key names (JSGenKeyName), or the context's list of the strings it keeps alive for keys of other Identifiers.
enum class JSGenIdentifierKeySource : uint8_t { Null, Parse, KeyName, KeptAlive };

// The VM's names whose keys the generator compares against or reads by on hot paths, made once per context state.
enum class JSGenKeyName : uint8_t {
    Arguments, Length, Name, UnderscoreProto, Object, ObjectPrivateName, Array, ArrayPrivateName, AssertPrivateName,
    ThisPrivateName, PrivateClassBrandPrivateName, PrivateBrandPrivateName,
    IteratorSymbol, AsyncIteratorSymbol, ReturnKeyword, ThrowKeyword, Next, Done, Value,
};

// The names the scope code compares against or declares (propertyNames() and its builtinNames()).
enum class JSGenName : uint8_t {
    Arguments, ThisPrivateName, NewTargetLocalPrivateName, DerivedConstructorPrivateName,
    PrivateClassBrandPrivateName, PrivateBrandPrivateName, StarNamespacePrivateName, MetaPrivateName,
};

// What the generator reads of a FunctionMetadataNode, which stays in C++.
struct JSGenFunctionMetadataTraits {
    SourceParseMode parseMode;
    ConstructorKind constructorKind;
    PrivateBrandRequirement privateBrandRequirement;
    bool isConstructorAndNeedsClassFieldInitializer;
    bool isSloppyModeHoistedFunction;
};

// What a generate entry reads of the code block it fills, and of how to generate it (the code generation modes by name:
// the Swift set's bits are its own).
struct JSGenCodeBlockTraits {
    CodeType codeType;
    bool isConstructor;
    bool isArrowFunction;
    bool isClassContext;
    PrivateBrandRequirement privateBrandRequirement;
    ConstructorKind constructorKind;
    SuperBinding superBinding;
    JSParserScriptMode scriptMode;
    NeedsClassFieldInitializer needsClassFieldInitializer;
    SourceParseMode parseMode;
    EvalContextType evalContextType;
    bool isBuiltinFunction;
    bool isBuiltinDefaultClassConstructor;
    bool isArrowFunctionContext;
    DerivedContextType derivedContextType;
    bool usesTypeProfiler;
    bool usesControlFlowProfiler;
    bool usesDebugger;
};

// How the Swift generator ended (BytecodeGenerator::generate's returns); the entry maps it to a ParserError.
enum class JSGenOutcome : uint8_t { Generated, OutOfMemory };

// The Options the generator reads, read once per generate entry.
struct JSGenOptions {
    unsigned switchJumpTableAmountThreshold;
    bool dumpBytecodesBeforeGeneratorification;
    bool alwaysUseShadowChicken;
    bool validateBytecode;
    bool useTailCalls;
    bool optimizeRecursiveTailCalls;
    bool useImportText;
    bool useCSSModuleScripts;
};

// The generator context, as the Swift generator sees it: no data, members only (knowledge/cxx-state-from-swift.md,
// "The empty-base facade"). The state is BytecodeGeneratorContextState, on a generate entry's stack; each member casts
// to it, checks its arguments against it, and reaches the VM, the code-block generator, the writer and the handle tables.
// No member runs script or calls back into Swift.
class __attribute__((swift_attr("~Sendable"))) BytecodeGeneratorContext {
public:
    BytecodeGeneratorContext(const BytecodeGeneratorContext&) = delete;
    BytecodeGeneratorContext& operator=(const BytecodeGeneratorContext&) = delete;
    [[noreturn]] BytecodeGeneratorContext(BytecodeGeneratorContext&&);
    ~BytecodeGeneratorContext();

    // The instruction stream (G3). append and patch are the free functions below, which Swift calls with a Span.
    ALWAYS_INLINE unsigned position();
    ALWAYS_INLINE uint8_t instructionByte(unsigned offset);
    unsigned addMetadata(OpcodeID);
    void setHasCheckpoints();
    void rewind(unsigned offset);
    void addOutOfLineJumpTarget(unsigned instructionOffset, int target);
    // Writes the code block's instructions; false if they do not fit its limits.
    bool finalizeCodeBlock();

    // The code block (G4, and what the UnlinkedCodeBlockGenerator members take; that class stays out of the module).
    unsigned numCalleeLocals();
    void setNumCalleeLocals(unsigned);
    unsigned numVars();
    void setNumVars(unsigned);
    unsigned addValueProfile();
    unsigned addUnaryArithProfile();
    unsigned addBinaryArithProfile();
    unsigned addIdentifier(JSGenIdentifierKey);
    void setNumParameters(unsigned);
    // The values the generator loads as constants (JSGenValue: JSValue does not import as a safe type).
    static JSGenValue encodedNumber(int32_t);
    static JSGenValue encodedNumber(uint32_t);
    static JSGenValue encodedNumber(double);
    static JSGenValue encodedNull();
    static JSGenValue encodedUndefined();
    static JSGenValue encodedEmpty();
    static JSGenValue encodedBoolean(bool);
    static JSGenValue encodedAsDoubleIfInt32(JSGenValue);
    static bool encodedIsBoolean(JSGenValue);
    static bool encodedIsInt32(JSGenValue);
    static int32_t encodedAsInt32(JSGenValue);
    // ASSERT_ENABLED, which FunctionCallResolveNode's @assert elision tests.
    static bool assertEnabled() { return ASSERT_ENABLED; }
    // FIXME: (rdar://186743273) Swift drops a static constexpr data member with no note; read these members directly when it imports them.
    static unsigned privateBrandOffset() { return PrivateNameEntry::privateBrandOffset; }
    static unsigned privateClassBrandOffset() { return PrivateNameEntry::privateClassBrandOffset; }
    unsigned addConstant(JSGenValue, SourceCodeRepresentation);
    unsigned addLinkTimeConstant(LinkTimeConstant);
    JSGenValue makeString(const Identifier&);
    JSGenValue stringForArrayBufferElement(const Identifier&, JSGenValue existing);
    JSGenValue makeOwnedString(const Identifier&);
    JSGenValue makeBigInt(const Identifier&, uint8_t radix, bool sign);
    unsigned addSymbolTableConstant(JSGenSymbolTable);
    void addExpressionInfo(unsigned instructionOffset, unsigned divot, unsigned startOffset, unsigned endOffset);
    void addTypeProfilerExpressionInfo(unsigned instructionOffset, unsigned startDivot, unsigned endDivot);
    void addOpProfileControlFlowBytecodeOffset(unsigned offset);
    void addExceptionHandler(const UnlinkedHandlerInfo&);
    unsigned addFunctionDecl(JSGenFunctionExecutable);
    unsigned addFunctionExpr(JSGenFunctionExecutable);
    void setHasTailCalls();
    void bitVectorListAppend(bool);
    unsigned takeBitVectorListAsBitVector();
    // A constant's value, read back by the peephole and the folds; and the cell reads on a value (H3).
    JSGenValue constantValue(VirtualRegister);
    TriState pureToBoolean(JSGenValue);
    JSGenConstantString constantStringKind(VirtualRegister);
    Identifier commonIdentifier(JSGenCommonIdentifier);
    Identifier readonlyPropertyWriteErrorMessage();
    std::optional<Identifier> destructuringErrorMessage(const Identifier& propertyName);
    IndexingType leastUpperBoundOfIndexingTypeAndValue(IndexingType, JSGenValue);
    // Lists built one entry at a time, then taken whole: identifier sets, eval variables, hoisting candidates (G4).
    void identifierListAppend(const Identifier&);
    unsigned takeIdentifierListAsSetConstant();
    void takeIdentifierListAsEvalVariables();
    void takeIdentifierListAsEvalHoistingCandidates();
    // PropertyListNode's private accessors: the list's names in the order its HashMap<UniquedStringImpl*, ...,
    // IdentifierRepHash> iterates them, then read by index (snapshotName).
    unsigned takeIdentifierListAsPrivateAccessorOrder();

    // Jump tables (G8).
    unsigned addSwitchJumpTable();
    unsigned addStringSwitchJumpTable();
    void initSimpleJumpTable(unsigned table, int32_t min, unsigned count, bool isList);
    void setSimpleJumpTableOffset(unsigned table, unsigned index, int32_t offset);
    void setSimpleJumpTableDefault(unsigned table, int32_t offset);

    // Symbol tables (G5); the C++ locks as BytecodeGenerator does (NoLockingNecessary: no other thread sees them yet).
    JSGenSymbolTable createSymbolTable(JSGenScopeType);
    JSGenSymbolTable cloneScopePart(JSGenSymbolTable);
    void setUsesSloppyEval(JSGenSymbolTable, bool);
    void symbolTableAdd(JSGenSymbolTable, const Identifier&, SymbolTableEntry);
    void symbolTableSet(JSGenSymbolTable, const Identifier&, SymbolTableEntry);
    SymbolTableEntry::Fast symbolTableGet(JSGenSymbolTable, const Identifier&);
    SymbolTableEntry::Fast symbolTableGet(JSGenSymbolTable, JSGenIdentifierKey);
    JSGenScopeType symbolTableScopeType(JSGenSymbolTable);
    // The generator's lexical scope stack as resolution reads it, pushed and popped with the Swift stack, so that
    // variable() looks a name up through every level in one call (a with scope's table is not read).
    void pushResolutionScope(JSGenSymbolTable, bool isWithScope);
    void popResolutionScope();
    unsigned resolutionScopeCount();
    JSGenResolvedVariable resolveVariable(JSGenIdentifierKey);
    ScopeOffset takeNextScopeOffset(JSGenSymbolTable);
    void symbolTableAddPrivateName(JSGenSymbolTable, const Identifier&, PrivateNameEntry);
    // The table's names in its own (WTF hash) order, then read by index. A snapshot keeps no reference: each source does.
    unsigned symbolTableSnapshot(JSGenSymbolTable);
    Identifier snapshotName(unsigned index);
    void setGeneratorFrameSymbolTable(JSGenSymbolTable);

    // The parse's variable environments (glue item 8), in their own order, then read by index.
    unsigned environmentSnapshot(uint32_t environment);
    uint16_t snapshotBits(unsigned index);

    // The scope code (D1): the parse's identifiers and the names, the parse's environments by index, the function
    // metadata, and what the scope code asks of a symbol table and the code block. The Swift keeps a variable's key
    // (JSGenIdentifierKey) instead of a copy of its Identifier. A parse identifier's key and a key name's are read
    // inline, with no lookup and no reference count change: the parsed root and the context state hold those strings.
    // The key of any other Identifier keeps its string alive until the context is cleared.
    Identifier parseIdentifier(JSParseIdentifier);
    JSGenIdentifierKey identifierKey(const Identifier&);
    JSGenIdentifierKey parseIdentifierKey(JSParseIdentifier);
    JSGenIdentifierKey keyNameKey(JSGenKeyName);
    Identifier wellKnownName(JSGenName);
    uint32_t createEnvironment();
    void environmentAdd(uint32_t environment, const Identifier&, uint16_t bits);
    unsigned environmentSize(uint32_t environment);
    void environmentMarkAllVariablesAsCaptured(uint32_t environment);
    bool environmentIsEverythingCaptured(uint32_t environment);
    bool environmentHasCapturedVariables(uint32_t environment);
    std::optional<uint16_t> environmentFind(uint32_t environment, const Identifier&);
    unsigned environmentPrivateNamesSize(uint32_t environment);
    std::optional<PrivateNameEntry> environmentPrivateNameFind(uint32_t environment, const Identifier&);
    Identifier functionMetadataName(uint32_t functionMetadata);
    JSGenFunctionMetadataTraits functionMetadataTraits(uint32_t functionMetadata);
    // What the statements and class codegen (F1) asks of an environment, and writes to a class constructor's metadata.
    unsigned environmentUsingDeclarationCount(uint32_t environment);
    bool environmentHasUsingDeclaration(uint32_t environment);
    bool environmentHasAwaitUsingDeclaration(uint32_t environment);
    bool environmentHasPrivateNames(uint32_t environment);
    bool environmentHasInstancePrivateMethodOrAccessor(uint32_t environment);
    bool environmentHasStaticPrivateMethodOrAccessor(uint32_t environment);
    // A copy of the environment's private names, as a handle (null when it has none).
    JSGenPrivateNames environmentPrivateNames(uint32_t environment);
    void setFunctionMetadataEcmaName(uint32_t functionMetadata, const Identifier&);
    void setFunctionMetadataClassSource(uint32_t functionMetadata, JSParseExtent classSource);
    void setFunctionMetadataNeedsClassFieldInitializer(uint32_t functionMetadata, bool);
    void setFunctionMetadataPrivateBrandRequirement(uint32_t functionMetadata, PrivateBrandRequirement);
    SuperBinding functionMetadataSuperBinding(uint32_t functionMetadata);
    static uint32_t propertyNameEnumeratorInitMode();
    void markIsNestedLexicalScope(JSGenSymbolTable);
    bool tdzLinkChainContains(JSGenTDZLink, JSGenIdentifierKey);
    void setScopeRegister(VirtualRegister);
    bool environmentCaptures(uint32_t environment, const Identifier&);
    bool trySetArgumentsLength(JSGenSymbolTable, unsigned length);
    bool trySetArgumentOffset(JSGenSymbolTable, unsigned argument, ScopeOffset);
    void setVariableDeclarations(uint32_t environment);
    void setLexicalDeclarations(uint32_t environment);
    void setModuleEnvironmentSymbolTableConstantRegisterOffset(int);
    bool constructorCallErrorMessage(const Identifier& constructorName, bool isClassConstructor, Identifier& message);
    static unsigned llintBaselineCalleeSaveSpaceAsVirtualRegisters();

    // TDZ links and private name environments (G7); the link from the entry is the handle the context starts with.
    JSGenTDZLink parentTDZLink();
    JSGenTDZLink takeIdentifierListAsTDZLink(JSGenTDZLink parent);
    JSGenPrivateNames parentPrivateNames();
    JSGenPrivateNames createPrivateNames(JSGenPrivateNames copyOf);
    std::optional<PrivateNameEntry> privateNamesFind(JSGenPrivateNames, const Identifier&);
    bool privateNamesIsEmpty(JSGenPrivateNames);
    // Adds to the first environment every name of the second it does not hold yet, in the second's own order, and
    // returns how many it added: the generator's merge of its private name stack, innermost first.
    unsigned privateNamesAddAbsent(JSGenPrivateNames, JSGenPrivateNames from);

    // Functions (G6). The parameter names, if any, are the identifier list.
    JSGenFunctionExecutable createFunctionExecutable(uint32_t functionMetadata, UnlinkedFunctionKind, ConstructAbility, JSParserScriptMode, JSGenTDZLink, bool hasParameterNames, JSGenPrivateNames, DerivedContextType, EvalContextType, NeedsClassFieldInitializer, PrivateBrandRequirement, bool isBuiltinDefaultClassConstructor);
    Identifier functionMetadataEcmaName(uint32_t functionMetadata);
    JSGenFunctionExecutable createDefaultConstructor(ConstructorKind, const Identifier& name, const Identifier& ecmaName, JSParseExtent classSource, NeedsClassFieldInitializer, PrivateBrandRequirement);
    // A class field initializer: its class element definitions appended in order, then taken by the function made from them.
    void classElementDefinitionAppend(const Identifier&, JSTextPosition, bool hasInitializerPosition, JSTextPosition initializerPosition, uint8_t kind);
    JSGenFunctionExecutable createClassFieldInitializerFunction(UnlinkedFunctionKind, JSParserScriptMode, JSGenTDZLink, JSGenPrivateNames, DerivedContextType, SuperBinding);

    // Template objects (G9): strings appended in order, then the descriptor made and added as a constant.
    void templateStringAppend(const Identifier& raw, bool hasCooked, const Identifier& cooked);
    unsigned takeTemplateStringsAsConstant(int endOffset);

    // Liveness at yield points (GA1), computed over the whole stream, then read by index.
    // Then each yield's live local count, the frame slots its save writes, and its live set's index in the code block's
    // bit vector table (one entry per distinct set).
    void computeGeneratorLiveness(unsigned yieldCount);
    unsigned liveLocalCount(unsigned yield);
    unsigned generatorSlotCount(unsigned yield);
    unsigned addLiveLocalsBitVector(unsigned yield);
    // The rewrite passes' reads (E1): an instruction's length in bytes, and the generator frame's scope size.
    unsigned instructionLength(unsigned offset);
    unsigned symbolTableScopeSize(JSGenSymbolTable);
    void symbolTableDidUseScopeOffset(JSGenSymbolTable, unsigned offset);
    // The generate entry's reads (E1): the code block's traits; the wrapper function's parameter names, as a snapshot
    // (snapshotName), or nullopt when there are none.
    JSGenCodeBlockTraits codeBlockTraits();
    std::optional<unsigned> wrapperFunctionParameterNamesSnapshot();
    // generate()'s writes (E1b): the code block's this register, and the dumps Options::dumpBytecodesBeforeGeneratorification
    // asks for around generatorification (after: false before it, true after).
    void setThisRegister(VirtualRegister);
    void dumpBytecodesForGeneratorification(bool after);
    // The rewrite passes (GA2-GA4) and ForInContext::finalize's def scan (G10).
    bool rangeDefinesLocal(unsigned start, unsigned end, VirtualRegister);

    // Codegen's helpers (H1-H10). A literal RegExp is its cell, from the VM's RegExp cache, or its error message.
    std::optional<JSGenValue> makeRegExp(const Identifier& pattern, const Identifier& flags, Identifier& errorMessage);
    void constantArrayAppend(JSGenValue);
    unsigned takeConstantArrayAsConstant(IndexingType, bool allDenseStrings);
    Identifier privateNameIdentifier(const Identifier& publicName);
    JSGenValue intrinsicConstantValue(BytecodeIntrinsicID);
    unsigned internalFieldIndex(JSGenInternalField);
    bool isSafeToRecurse();
    JSGenOptions options();
    uint64_t speculationFromString(const Identifier&);
    // The structure flags the proxy trap intrinsics test (Structure.h stays out of the Swift module).
    static uint32_t proxyGetAndSetTrapsValidationFlags();
    static uint32_t proxyTrapsExceptGetAndSetValidationFlags();
    std::optional<uint32_t> parseIndex(const Identifier&);
    Identifier identifierFromASCII(const std::string&);
    char16_t singleCharacter(const Identifier&);
    // The message for a non-object returned from a derived class's constructor, if the class has a name and the message fits.
    std::optional<Identifier> derivedConstructorReturnTypeErrorMessage(const Identifier& className);


protected:
    BytecodeGeneratorContext() = default;

    static constexpr unsigned identifierKeySourceBits = 2;
    static constexpr uint32_t maxIdentifierKeyIndex = (1u << (32 - identifierKeySourceBits)) - 1;
    static JSGenIdentifierKey makeIdentifierKey(UniquedStringImpl*, JSGenIdentifierKeySource, unsigned index);

private:
    UniquedStringImpl* identifierForKey(JSGenIdentifierKey);

public:
    // The state, for the inline members and free functions; its class is defined in the .cpp, out of Swift's sight.
    class BytecodeGeneratorContextState& state();
};

// Swift sees each as a function taking a Span (SafeInteropWrappers), with no unsafe.
void bytecodeGeneratorAppend(BytecodeGeneratorContext&, std::span<const uint8_t> bytes NOESCAPE);
void bytecodeGeneratorPatchOperand(BytecodeGeneratorContext&, unsigned instructionStart, unsigned offset, uint32_t bits, unsigned width);
// ForInContext.finalize's rewrite of the instruction at offset: bytes, whole instructions of its length together, written
// over it in one step and checked once.
void bytecodeGeneratorOverwriteInstruction(BytecodeGeneratorContext&, unsigned offset, std::span<const uint8_t> bytes NOESCAPE);
// GA2 and GA3: every stored jump target, the handlers, the control-flow and type-profiler offsets and the expression info
// remapped by the steps, as UnlinkedCodeBlockGenerator::applyModification did with the rewriter.
void bytecodeGeneratorRemapOffsets(BytecodeGeneratorContext&, std::span<const BytecodeOffsetRemap> steps NOESCAPE);
// GA4: the stream rebuilt front to back, the bytes between edits copied, each edit (by ascending offset) applied in turn.
void bytecodeGeneratorRewriteStream(BytecodeGeneratorContext&, std::span<const BytecodeStreamEdit> edits NOESCAPE, std::span<const uint8_t> fragments NOESCAPE);
// GA1's input: yield index -> the offset of its op_yield.
void bytecodeGeneratorSetYieldPoint(BytecodeGeneratorContext&, unsigned yield, unsigned instructionOffset);
// A string switch's jump table in one call: clauses holds, per clause in source order, the JSParseIdentifier index of
// its name and its jump offset; each is added in turn (the first of a duplicate name wins), then the default offset.
void bytecodeGeneratorFillStringJumpTable(BytecodeGeneratorContext&, unsigned table, std::span<const int32_t> clauses NOESCAPE, int32_t defaultOffset);
// An immediate or character switch's jump table in one call: branchOffsets is the whole table, an offset per key from min
// (0 for none) when dense, or (key, offset) pairs when isList; then the default offset.
void bytecodeGeneratorFillSimpleJumpTable(BytecodeGeneratorContext&, unsigned table, int32_t min, bool isList, std::span<const int32_t> branchOffsets NOESCAPE, int32_t defaultOffset);

// One per VM (VM::bytecodeGeneratorContextState), begun for a function and cleared after it, so that its containers
// keep their capacity from one function to the next; a generation nested in another gets one of its own.
class BytecodeGeneratorContextState final : public BytecodeGeneratorContext {
    WTF_MAKE_NONCOPYABLE(BytecodeGeneratorContextState);
    WTF_MAKE_NONMOVABLE(BytecodeGeneratorContextState);
    WTF_MAKE_TZONE_ALLOCATED(BytecodeGeneratorContextState);
public:
    explicit BytecodeGeneratorContextState(VM&);

    void begin(ParsedRootStorage&, const SourceCode&, UnlinkedCodeBlock*, const RefPtr<TDZEnvironmentLink>& parentScopeTDZVariables, const FixedVector<Identifier>* generatorOrAsyncWrapperFunctionParameterNames, const PrivateNameEnvironment*);
    void clear();
    bool isInUse() const { return m_inUse; }

    VM& vm() { return m_vm; }
    UnlinkedCodeBlockGenerator& codeBlock() { return *m_codeBlock; }
    JSInstructionStreamWriter& writer() { return m_writer; }
    OptionSet<CodeGenerationMode> codeGenerationMode;

    // Every byte of the stream is in exactly one whole instruction: each append checks that its bytes are one, a patch
    // writes only operand bytes of an instruction at a recorded start, a rewind goes back to the start of the last
    // instruction, and an overwrite replaces one instruction at a recorded start with whole ones of its length. So
    // finalizeCodeBlock does not walk the stream. The recorded starts are those of the instructions a patch or an
    // overwrite can name (bytecodeGeneratorIsPatchedInPlace), each a start a walk of the stream finds; the rest are not recorded, so that
    // the append of any other instruction stores only its start as the last one.
    NEVER_INLINE void recordInstructionStart(unsigned offset);
    bool isInstructionStart(unsigned offset);
    void checkOperandPatch(unsigned instructionStart, unsigned offset, size_t width);
    void recordInstructionStartsIfMoved()
    {
        if (m_instructionStartsMoved) [[unlikely]]
            recordInstructionStartsAfterRewrite();
    }

private:
    friend class BytecodeGeneratorContext;
    friend void bytecodeGeneratorRemapOffsets(BytecodeGeneratorContext&, std::span<const BytecodeOffsetRemap> steps NOESCAPE);
    friend void bytecodeGeneratorSetYieldPoint(BytecodeGeneratorContext&, unsigned, unsigned);
    friend void bytecodeGeneratorAppend(BytecodeGeneratorContext&, std::span<const uint8_t> bytes NOESCAPE);
    friend void bytecodeGeneratorRewriteStream(BytecodeGeneratorContext&, std::span<const BytecodeStreamEdit> edits NOESCAPE, std::span<const uint8_t> fragments NOESCAPE);
    friend void bytecodeGeneratorOverwriteInstruction(BytecodeGeneratorContext&, unsigned, std::span<const uint8_t> bytes NOESCAPE);

    void recordInstructionStartsAfterRewrite();

    // Entry 0 is null, and Swift can make the handle of index 0 (JSGenSymbolTable()).
    SymbolTable& symbolTable(JSGenSymbolTable handle)
    {
        RELEASE_ASSERT(handle.index);
        return *m_symbolTables[handle.index];
    }
    TDZEnvironmentLink* tdzLink(JSGenTDZLink handle) { return m_tdzLinks[handle.index].get(); }
    PrivateNameEnvironment* privateNames(JSGenPrivateNames handle) { return m_privateNames[handle.index].get(); }

    struct ResolutionScope {
        JSGenSymbolTable table;
        bool isWithScope;
    };

    // Set by begin() for one function; null while the state is cleared.
    ParsedRootStorage& root() { return *m_root; }
    const SourceCode& source() { return *m_source; }

    VM& m_vm;
    ParsedRootStorage* m_root { nullptr };
    const SourceCode* m_source { nullptr };
    bool m_inUse { false };
    std::unique_ptr<UnlinkedCodeBlockGenerator> m_codeBlock;
    JSInstructionStreamWriter m_writer;
    // Cells live until the code block holds them: the entry's DeferGC keeps them, as it did the C++ generator's.
    Vector<SymbolTable*> m_symbolTables;
    Vector<ResolutionScope> m_resolutionScopes;
    Vector<RefPtr<TDZEnvironmentLink>> m_tdzLinks;
    Vector<std::unique_ptr<PrivateNameEnvironment>> m_privateNames;
    Vector<UnlinkedFunctionExecutable*> m_functions;
    Vector<UnlinkedFunctionExecutable::ClassElementDefinition> m_classElementDefinitions;
    Strong<SymbolTable> m_generatorFrameSymbolTable;
    const FixedVector<Identifier>* m_generatorOrAsyncWrapperFunctionParameterNames { nullptr };
    Vector<Identifier, 0, UnsafeVectorOverflow> m_identifierList;
    Vector<UniquedStringImpl*> m_snapshotNames;
    // The VM's key names and their keys, by JSGenKeyName, made in the constructor.
    Vector<Ref<UniquedStringImpl>> m_keyNames;
    Vector<JSGenIdentifierKey> m_keyNameKeys;
    // The strings of the keys identifierKey(const Identifier&) made, so none is freed (and its address reused) while
    // the generator may still hold its key.
    Vector<Ref<UniquedStringImpl>> m_keyAlive;
    Vector<uint16_t> m_snapshotBits;
    TemplateObjectDescriptor::StringVector m_templateRawStrings;
    TemplateObjectDescriptor::OptionalStringVector m_templateCookedStrings;
    HashSet<Ref<TemplateObjectDescriptor>> m_templateObjectDescriptors;
    HashMap<int, JSTemplateObjectDescriptor*, WTF::IntHash<int>, WTF::UnsignedWithZeroKeyHashTraits<int>> m_templateDescriptors;
    Vector<JSValue> m_constantArray;
    Vector<bool> m_bitVectorList;
    Vector<unsigned> m_yieldPoints;
    Vector<FastBitVector> m_yieldLiveness;
    Vector<unsigned> m_yieldSlotCounts;
    HashMap<BitVector, unsigned> m_liveLocalsBitVectorIndices;
    // The offsets bytecodeGeneratorRemapOffsets checked to be instruction starts (or the end), ascending, at which
    // bytecodeGeneratorRewriteStream applies its edits.
    Vector<unsigned> m_rewriteOffsets;
    // The rewrite's new stream, swapped with the writer's, so that it keeps its capacity.
    JSInstructionStreamWriter::InstructionBuffer m_rewriteBuffer;
    // Bit k % 64 of word k / 64 is set when a recorded instruction starts at offset k.
    Vector<uint64_t> m_instructionStarts;
    // The start of the last instruction appended, none after a rewind.
    static constexpr unsigned noInstructionStart = std::numeric_limits<unsigned>::max();
    unsigned m_lastInstructionStart { noInstructionStart };
    // A rewrite moved the instructions after each range it replaced: the next reader of the starts records them again
    // with a walk of the stream.
    bool m_instructionStartsMoved { false };
};

ALWAYS_INLINE BytecodeGeneratorContextState& BytecodeGeneratorContext::state() { return static_cast<BytecodeGeneratorContextState&>(*this); }

ALWAYS_INLINE unsigned BytecodeGeneratorContext::position() { return state().writer().position(); }

ALWAYS_INLINE JSGenIdentifierKey BytecodeGeneratorContext::makeIdentifierKey(UniquedStringImpl* impl, JSGenIdentifierKeySource source, unsigned index)
{
    ASSERT(impl);
    RELEASE_ASSERT(index <= maxIdentifierKeyIndex);
    return { std::bit_cast<uintptr_t>(impl), index << identifierKeySourceBits | static_cast<uint32_t>(source) };
}

ALWAYS_INLINE JSGenIdentifierKey BytecodeGeneratorContext::parseIdentifierKey(JSParseIdentifier identifier)
{
    auto* impl = state().root().identifierOrNull(identifier.index);
    if (!impl)
        return { };
    return makeIdentifierKey(impl, JSGenIdentifierKeySource::Parse, identifier.index);
}

ALWAYS_INLINE JSGenIdentifierKey BytecodeGeneratorContext::keyNameKey(JSGenKeyName name) { return state().m_keyNameKeys[static_cast<unsigned>(name)]; }

// Plan-review condition (a): every read and write of the buffer is checked against the position in release builds.
ALWAYS_INLINE uint8_t BytecodeGeneratorContext::instructionByte(unsigned offset)
{
    auto& writer = state().writer();
    RELEASE_ASSERT(offset < writer.position());
    return writer.m_instructions[offset];
}

// Opcode.cpp's opcodeLengths for the bytecodes, in an array whose size checks the index.
inline constexpr std::array<unsigned, NUMBER_OF_BYTECODE_IDS> bytecodeGeneratorOpcodeLengths {
#define BYTECODE_GENERATOR_OPCODE_LENGTH(opcode, length) length,
    FOR_EACH_BYTECODE_ID(BYTECODE_GENERATOR_OPCODE_LENGTH)
#undef BYTECODE_GENERATOR_OPCODE_LENGTH
};
#define BYTECODE_GENERATOR_OPCODE_COUNT(opcode, length) + 1
static_assert(0 FOR_EACH_BYTECODE_ID(BYTECODE_GENERATOR_OPCODE_COUNT) == NUMBER_OF_BYTECODE_IDS);
#undef BYTECODE_GENERATOR_OPCODE_COUNT

// The length of the whole instruction at the start of bytes, read as Instruction.h's opcodeID() and size() read one, or
// 0 when bytes does not start with one: an opcode past the bytecodes, a wide prefix with no opcode after it or with a
// prefix as its opcode, or operands past the end. Every walk of the stream checks each instruction with it.
ALWAYS_INLINE size_t bytecodeGeneratorInstructionLength(std::span<const uint8_t> bytes NOESCAPE)
{
    static_assert(maxJSOpcodeIDWidth == OpcodeSize::Narrow);
    if (bytes.empty())
        return 0;
    bool isWide = bytes[0] == op_wide16 || bytes[0] == op_wide32;
    if (isWide && (bytes.size() < 2 || bytes[1] == op_wide16 || bytes[1] == op_wide32))
        return 0;
    if (bytes[isWide] >= NUMBER_OF_BYTECODE_IDS)
        return 0;
    // As Instruction.h's size(): the one-byte opcode, its operands at the prefix's width, and the prefix.
    size_t operandShift = bytes[0] == op_wide32 ? 2 : (bytes[0] == op_wide16 ? 1 : 0);
    size_t length = 1 + (static_cast<size_t>(bytecodeGeneratorOpcodeLengths[bytes[isWide]]) << operandShift) + isWide;
    return length <= bytes.size() ? length : 0;
}

// The instructions written over after they are appended: the jumps setJumpTarget points at a label, the inline capacity
// StaticPropertyAnalyzer sets, and the ones ForInContext.finalize rewrites. On an emitter's constant encoding this folds,
// so the other emitters record nothing.
ALWAYS_INLINE bool bytecodeGeneratorIsPatchedInPlace(std::span<const uint8_t> bytes)
{
    auto opcodeID = static_cast<OpcodeID>(bytes[bytes[0] == op_wide16 || bytes[0] == op_wide32]);
    switch (opcodeID) {
    case op_create_this:
    case op_new_object:
    case op_enumerator_get_by_val:
    case op_enumerator_in_by_val:
    case op_enumerator_put_by_val:
        return true;
    default:
        return isBranch(opcodeID);
    }
}

ALWAYS_INLINE bool BytecodeGeneratorContextState::isInstructionStart(unsigned offset)
{
    size_t word = offset / 64;
    return word < m_instructionStarts.size() && ((m_instructionStarts[word] >> (offset % 64)) & 1);
}

// The bytes [offset, offset + width) are one operand, at its width, of the instruction starting at instructionStart, a
// recorded start: its prefix and opcode, which its length is read from, are not written, so every start stays one of a
// whole instruction. The length is read as at a whole instruction's start, which a recorded start is; the opcode check
// keeps the table read in bounds even so.
ALWAYS_INLINE void BytecodeGeneratorContextState::checkOperandPatch(unsigned instructionStart, unsigned offset, size_t width)
{
    recordInstructionStartsIfMoved();
    RELEASE_ASSERT(isInstructionStart(instructionStart));
    RELEASE_ASSERT(width <= m_writer.size() && offset <= m_writer.size() - width && offset > instructionStart);
    auto instruction = m_writer.m_instructions.span().subspan(instructionStart);
    size_t operandShift = instruction[0] == op_wide32 ? 2 : (instruction[0] == op_wide16 ? 1 : 0);
    size_t isWide = !!operandShift;
    size_t firstOperand = instructionStart + 1 + isWide;
    RELEASE_ASSERT(offset >= firstOperand);
    uint8_t opcodeID = instruction[isWide];
    RELEASE_ASSERT(opcodeID < NUMBER_OF_BYTECODE_IDS);
    size_t length = 1 + (static_cast<size_t>(bytecodeGeneratorOpcodeLengths[opcodeID]) << operandShift) + isWide;
    RELEASE_ASSERT(offset + width <= instructionStart + length);
    RELEASE_ASSERT(width == size_t { 1 } << operandShift && !((offset - firstOperand) & (width - 1)));
}

// The bytes are one whole instruction, the last one, recorded as a start if it can be patched: on the emitters' constant
// encodings the check and the choice fold to a few compares. The stream ends at the position (a rewind and a rewrite leave
// the writer at its end), where it goes.
ALWAYS_INLINE void bytecodeGeneratorAppend(BytecodeGeneratorContext& context, std::span<const uint8_t> bytes NOESCAPE)
{
    RELEASE_ASSERT(bytecodeGeneratorInstructionLength(bytes) == bytes.size());
    auto& state = context.state();
    auto& writer = state.writer();
    size_t position = writer.m_instructions.size();
    writer.m_instructions.grow(position + bytes.size());
    memcpySpan(writer.m_instructions.mutableSpan().subspan(position, bytes.size()), bytes);
    writer.seek(position + bytes.size());
    state.m_lastInstructionStart = position;
    if (bytecodeGeneratorIsPatchedInPlace(bytes))
        state.recordInstructionStart(position);
}

// An operand of width bytes (1, 2 or 4), the low bytes of bits in little-endian order as the emitters encode one, written
// over the stream at offset with the patch's check: each width is a fixed-width store, with no span copy.
ALWAYS_INLINE void bytecodeGeneratorPatchOperand(BytecodeGeneratorContext& context, unsigned instructionStart, unsigned offset, uint32_t bits, unsigned width)
{
    auto& state = context.state();
    state.checkOperandPatch(instructionStart, offset, width);
    auto destination = state.writer().m_instructions.mutableSpan().subspan(offset, width);
    switch (width) {
    case 4:
        destination[3] = static_cast<uint8_t>(bits >> 24);
        destination[2] = static_cast<uint8_t>(bits >> 16);
        [[fallthrough]];
    case 2:
        destination[1] = static_cast<uint8_t>(bits >> 8);
        [[fallthrough]];
    case 1:
        destination[0] = static_cast<uint8_t>(bits);
        return;
    default:
        RELEASE_ASSERT_NOT_REACHED();
    }
}

} // namespace JSC
