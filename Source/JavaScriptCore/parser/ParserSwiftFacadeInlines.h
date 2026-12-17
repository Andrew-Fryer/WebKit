/*
 *  Copyright (C) 1999-2001 Harri Porten (porten@kde.org)
 *  Copyright (C) 2001 Peter Kelly (pmk@post.com)
 *  Copyright (C) 2003-2023 Apple Inc. All rights reserved.
 *  Copyright (C) 2003-2024 Apple Inc. All rights reserved.
 *  Copyright (C) 2026 Apple Inc. All rights reserved.
 *
 *  This library is free software; you can redistribute it and/or
 *  modify it under the terms of the GNU Library General Public
 *  License as published by the Free Software Foundation; either
 *  version 2 of the License, or (at your option) any later version.
 *
 *  This library is distributed in the hope that it will be useful,
 *  but WITHOUT ANY WARRANTY; without even the implied warranty of
 *  MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the GNU
 *  Library General Public License for more details.
 *
 *  You should have received a copy of the GNU Library General Public License
 *  along with this library; see the file COPYING.LIB.  If not, write to
 *  the Free Software Foundation, Inc., 51 Franklin Street, Fifth Floor,
 *  Boston, MA 02110-1301, USA.
 *
 */

/*
 * Copyright (C) 2010-2019 Apple Inc. All rights reserved.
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

// The facade the Swift parser (ParserEntry.swift) calls for everything that stays C++ during a parse: identifiers, the
// C++ containers of each scope, the SourceProviderCache, the module and debugger data, and the FunctionMetadataNodes
// and environments the Swift tree refers to. Swift receives it inout and holds only handles (ParserSwiftTypes.h): indices into
// JSParseState's tables, checked on every load, which die with the parse.
//
// The shape is LiteralParserSwiftTypes.h's JSONParseSink: no data members, not copyable, a move constructor that crashes
// (Swift relocates a noncopyable C++ object only through it), and a user-provided destructor so that Swift passes it by
// address. Its members reach the JSParseState through state(), a static_cast that holds because every JSParseFacade is
// a JSParseState. Every member is non-const, and none names VM or ParserArena, which are kept out of the Swift module. The members
// on a hot path are ALWAYS_INLINE so that the importer compiles them into the Swift; the forwarders without it (the
// scope-merging and cache members, for one) are ordinary calls into the JSParseState's own members.

#pragma once

#include "BuiltinNames.h"
#include "BytecodeGeneratorContext.h" // The Swift bytecode generator's context, which no installed header reaches.
#include "DebuggerParseData.h"
#include "IdentifierInlines.h" // IdentifierArena::makeLatin1Identifier calls Identifier::createLatin1.
#include "LexerUnicodeProperties.h"
#include "ModuleScopeData.h"
#include "Nodes.h" // createRootFunctionMetadata makes a FunctionMetadataNode.
#include "Options.h"
#include "ParserArena.h"
#include "ParserError.h"
#include "ParserSwiftTypes.h"
#include "SourceProviderCache.h"
#include "SourceProviderCacheItem.h"
#include "VM.h"
#include "VariableEnvironment.h"
#include "VariableEnvironmentInlines.h"
#include <array>
#include <tuple>
#include <wtf/CompactPointerTuple.h>
#include <wtf/FastFloat.h>
#include <wtf/text/StringBuilder.h>

namespace JSC {

class JSParseState;

// The error message is printed into a StringPrintStream, which takes a token's characters or an identifier
// through UTF-8 with lenient conversion: an unpaired surrogate comes back as U+FFFD.
void appendParseErrorCharactersReplacingUnpairedSurrogates(StringBuilder&, std::span<const char16_t>);

// ICU's u_hasBinaryProperty, out of line: the Swift importer does not see wtf/Platform.h's U_DISABLE_RENAMING, so it
// would call the versioned name, which libicucore does not export.
bool isNonLatin1IdentifierStart(uint32_t);
bool isNonLatin1IdentifierPart(uint32_t);

// ParseInt.h's parseIntOverflow, which this header does not include: its static functions would be compiled into every
// importer.
double parseIntOverflow8(std::span<const uint8_t> characters NOESCAPE, int radix);

// The VM's names the lexer and the parser compare with or produce, at identifier handles 1 to count: Keywords.table's
// keywords (CommonIdentifiers.h's own list) and the other names the parser and the lexer read from vm.propertyNames.
#define JSC_PARSER_SWIFT_KEYWORD_NAME(name) name##Keyword,
#define JSC_PARSER_SWIFT_OTHER_NAMES(macro) \
    macro(arguments) macro(async) macro(eval) macro(nullIdentifier) macro(of) macro(usingIdentifier) macro(as) \
    macro(from) macro(set) macro(get) macro(target) macro(prototype) macro(length) macro(Function) macro(constructor) \
    macro(underscoreProto) macro(useStrictIdentifier) macro(starDefaultPrivateName) macro(starNamespacePrivateName) \
    macro(undefinedPrivateName) macro(metaPrivateName) macro(constructorPrivateField) macro(generatorPrivateName) \
    macro(generatorFramePrivateName) macro(generatorStatePrivateName) macro(generatorValuePrivateName) \
    macro(generatorResumeModePrivateName) macro(hasOwnProperty) macro(construct) macro(Reflect)
#define JSC_PARSER_SWIFT_OTHER_NAME(name) name,
enum class JSParseWellKnownName : uint8_t {
    JSC_COMMON_IDENTIFIERS_EACH_KEYWORD(JSC_PARSER_SWIFT_KEYWORD_NAME)
    JSC_PARSER_SWIFT_OTHER_NAMES(JSC_PARSER_SWIFT_OTHER_NAME)
    JSC_PARSER_SWIFT_OTHER_NAME(meta) // builtinNames().metaPublicName(), import.meta's: CommonIdentifiers has no meta.
    // builtinNames()' call and apply names, which the Swift tree builder's call-node choice compares with.
    JSC_PARSER_SWIFT_OTHER_NAME(callPublicName)
    JSC_PARSER_SWIFT_OTHER_NAME(callPrivateName)
    JSC_PARSER_SWIFT_OTHER_NAME(applyPublicName)
    JSC_PARSER_SWIFT_OTHER_NAME(applyPrivateName)
    Count
};
#undef JSC_PARSER_SWIFT_OTHER_NAME
#undef JSC_PARSER_SWIFT_KEYWORD_NAME

// Which of a scope's containers a member changes.
enum class JSParseEnvironmentKind : uint8_t { Lexical, Declared };
enum class JSParseNameSetKind : uint8_t { DeclaredParameters, VariablesBeingHoisted, ClosedVariableCandidates };

// VariableEnvironmentEntry's traits, one bit each, as environmentAdd sets them and environmentTraits reports them.
enum class JSParseVariableTrait : uint16_t {
    Captured = 1 << 0, Const = 1 << 1, Var = 1 << 2, Let = 1 << 3, Exported = 1 << 4, Imported = 1 << 5,
    ImportedNamespace = 1 << 6, Function = 1 << 7, Parameter = 1 << 8, SloppyModeHoistedFunction = 1 << 9,
    PrivateField = 1 << 10, PrivateMethod = 1 << 11, PrivateGetter = 1 << 12, PrivateSetter = 1 << 13,
    FunctionDeclaration = 1 << 14, Using = 1 << 15,
};

// VariableEnvironment::PrivateDeclarationResult, as declarePrivateAccessor returns it.
enum class JSParsePrivateDeclarationResult : uint8_t { Success, DuplicatedName, InvalidStaticNonStatic };
static_assert(static_cast<uint8_t>(VariableEnvironment::PrivateDeclarationResult::Success) == static_cast<uint8_t>(JSParsePrivateDeclarationResult::Success));
static_assert(static_cast<uint8_t>(VariableEnvironment::PrivateDeclarationResult::DuplicatedName) == static_cast<uint8_t>(JSParsePrivateDeclarationResult::DuplicatedName));
static_assert(static_cast<uint8_t>(VariableEnvironment::PrivateDeclarationResult::InvalidStaticNonStatic) == static_cast<uint8_t>(JSParsePrivateDeclarationResult::InvalidStaticNonStatic));

// UnlinkedFunctionExecutable::ClassElementDefinition::Kind, as classElementDefinitionKind returns it.
enum class JSParseClassElementKind : uint8_t { FieldWithLiteralPropertyKey, FieldWithComputedPropertyKey, FieldWithPrivatePropertyKey, StaticInitializationBlock };
static_assert(static_cast<uint8_t>(UnlinkedFunctionExecutable::ClassElementDefinition::Kind::FieldWithLiteralPropertyKey) == static_cast<uint8_t>(JSParseClassElementKind::FieldWithLiteralPropertyKey));
static_assert(static_cast<uint8_t>(UnlinkedFunctionExecutable::ClassElementDefinition::Kind::FieldWithComputedPropertyKey) == static_cast<uint8_t>(JSParseClassElementKind::FieldWithComputedPropertyKey));
static_assert(static_cast<uint8_t>(UnlinkedFunctionExecutable::ClassElementDefinition::Kind::FieldWithPrivatePropertyKey) == static_cast<uint8_t>(JSParseClassElementKind::FieldWithPrivatePropertyKey));
static_assert(static_cast<uint8_t>(UnlinkedFunctionExecutable::ClassElementDefinition::Kind::StaticInitializationBlock) == static_cast<uint8_t>(JSParseClassElementKind::StaticInitializationBlock));

// The builtin private names Parser.parseClass declares.
enum class JSParseClassBuiltinName : uint8_t { StaticInitializerBlock, PrivateBrand, PrivateClassBrand };

// MathCommon.h's operationMathPow, which the Swift tree builder's constant fold of ** calls.
// FIXME: Call operationMathPow directly when Swift imports an extern "C" function declared inside a C++ namespace.
inline double JSParseMathPow(double x, double y) { return operationMathPow(x, y); }

// What adoptRootScope moves into the parsed root's storage: the root scope's two environments, as storage indices, and
// the number of its function declarations, which adoptRootFunction moves one at a time.
struct JSParseRootScope {
    uint32_t varDeclarations { 0 };
    uint32_t lexicalVariables { 0 };
    uint32_t functionCount { 0 };
};

template<typename State>
class __attribute__((swift_attr("~Sendable"))) JSParseFacadeBase {
public:
    JSParseFacadeBase(const JSParseFacadeBase&) = delete;
    JSParseFacadeBase& operator=(const JSParseFacadeBase&) = delete;
    [[noreturn]] JSParseFacadeBase(JSParseFacadeBase&&) { RELEASE_ASSERT_NOT_REACHED(); }
    ~JSParseFacadeBase() { }

    // Identifiers (IdentifierArena), each returning a new handle. The spans are characters Swift lexed or decoded.
    ALWAYS_INLINE JSParseIdentifier makeIdentifier8(std::span<const uint8_t> characters NOESCAPE) { auto& s = state(); return s.addIdentifier(s.identifierArena().makeIdentifier(s.vm(), spanReinterpretCast<const Latin1Character>(characters))); }
    // The handle of a one-character identifier the arena has cached, or the null handle when it has not (or the handle table is full): the
    // caller then makes it with makeIdentifier8 or 16. The hit path calls nothing.
    ALWAYS_INLINE JSParseIdentifier cachedShortIdentifier(uint32_t character) { return state().addCachedShortIdentifier(character); }
    ALWAYS_INLINE JSParseIdentifier makeIdentifier16(std::span<const char16_t> characters NOESCAPE) { auto& s = state(); return s.addIdentifier(s.identifierArena().makeIdentifier(s.vm(), characters)); }
    ALWAYS_INLINE JSParseIdentifier makeLatin1Identifier(std::span<const char16_t> characters NOESCAPE) { auto& s = state(); return s.addIdentifier(s.identifierArena().makeLatin1Identifier(s.vm(), characters)); }
    ALWAYS_INLINE JSParseIdentifier makeEmptyIdentifier() { auto& s = state(); return s.addIdentifier(s.vm().propertyNames->emptyIdentifier.impl()); }
    ALWAYS_INLINE JSParseIdentifier makeNumericIdentifier(double number) { auto& s = state(); return s.addIdentifier(s.identifierArena().makeNumericIdentifier(s.vm(), number)); }
    // JSBigInt::parseInt checks its radix only with a debug ASSERT; the lexer produces only these four.
    ALWAYS_INLINE JSParseIdentifier makeBigIntDecimalIdentifier(JSParseIdentifier digits, uint8_t radix) { RELEASE_ASSERT(radix == 2 || radix == 8 || radix == 10 || radix == 16); auto& s = state(); return s.addIdentifierOrNull(s.identifierArena().makeBigIntDecimalIdentifier(s.vm(), s.identifier(digits), radix)); }
    static constexpr ASCIILiteral instanceComputedFieldPrefix = "instanceComputedName"_s;
    static constexpr ASCIILiteral staticComputedFieldPrefix = "staticComputedName"_s;
    ALWAYS_INLINE JSParseIdentifier makeComputedFieldPrivateIdentifier(ClassElementTag tag, unsigned id) { auto& s = state(); return s.addIdentifier(s.identifierArena().makePrivateIdentifier(s.vm(), tag == ClassElementTag::Instance ? instanceComputedFieldPrefix : staticComputedFieldPrefix, id)); }
    // A builtin's @name: the well-known symbol or private name it spells, or the null handle for a name the builtin names do not hold.
    ALWAYS_INLINE JSParseIdentifier makeBuiltinIdentifier8(std::span<const uint8_t> characters NOESCAPE, bool isWellKnownSymbol) { auto& s = state(); auto span = spanReinterpretCast<const Latin1Character>(characters); auto& names = s.vm().propertyNames->builtinNames(); auto* symbol = isWellKnownSymbol ? names.lookUpWellKnownSymbol(span) : names.lookUpPrivateName(span); return symbol ? s.addIdentifier(s.identifierArena().makeIdentifier(s.vm(), symbol)) : JSParseIdentifier { }; }
    ALWAYS_INLINE JSParseIdentifier makeBuiltinIdentifier16(std::span<const char16_t> characters NOESCAPE, bool isWellKnownSymbol) { auto& s = state(); auto& names = s.vm().propertyNames->builtinNames(); auto* symbol = isWellKnownSymbol ? names.lookUpWellKnownSymbol(characters) : names.lookUpPrivateName(characters); return symbol ? s.addIdentifier(s.identifierArena().makeIdentifier(s.vm(), symbol)) : JSParseIdentifier { }; }
    // Well-known names are at fixed handles: Swift computes them as this does.
    ALWAYS_INLINE JSParseIdentifier wellKnownIdentifier(JSParseWellKnownName name) { RELEASE_ASSERT(name < JSParseWellKnownName::Count); return { static_cast<uint32_t>(name) + 1 }; }
    ALWAYS_INLINE uintptr_t identifierKey(JSParseIdentifier a) { auto* x = state().identifierOrNull(a); return std::bit_cast<uintptr_t>(x); }
    // Entry 0 and the null name's entry (the well-known nullIdentifier) are null; every other entry is non-null.
    ALWAYS_INLINE bool sameIdentifier(JSParseIdentifier a, JSParseIdentifier b) { auto& s = state(); return s.identifierOrNull(a) == s.identifierOrNull(b); }
    // The key of a well-known name, from a fixed table, so a constant name costs no check; identifierKey(a) == wellKnownKey(name) is
    // sameIdentifier(a, wellKnownIdentifier(name)): two names are equal when their impl pointers are, and the key of the null handle is 0.
    ALWAYS_INLINE uintptr_t wellKnownKey(JSParseWellKnownName name) { return state().wellKnownKey(name); }

    // Scopes: the C++ containers of each scope Swift pushes, by its depth, which must be a live one.
    ALWAYS_INLINE JSParseScope pushScope() { return state().pushScope(); }
    // The whole container work of popping a scope in one crossing (Scope.popScope in ParserScopeStack.swift); flags are
    // JSParseState's pop bits.
    ALWAYS_INLINE JSParsePoppedScope popScope(JSParseScope nested, JSParseScope parent, uint8_t flags) { return state().popScope(nested, parent, flags); }
    ALWAYS_INLINE bool environmentAdd(JSParseScope scope, JSParseEnvironmentKind kind, JSParseIdentifier identifier, uint16_t traits) { auto& s = state(); auto result = s.environment(scope, kind).add(RefPtr<UniquedStringImpl> { s.identifier(identifier) }); s.setTraits(result.iterator->value, traits); return result.isNewEntry; }
    // Scope::declareParameter's three outcomes, as bits: isDuplicateParameter, isArgumentsIdent and isValidStrictMode.
    static constexpr uint8_t declaredParameterDuplicate = 1;
    static constexpr uint8_t declaredParameterIsArguments = 2;
    static constexpr uint8_t declaredParameterValidStrictMode = 4;
    // Scope::declareParameter's body (Parser.h): one hash probe, the entry updated in place, the name added to the declared parameters.
    ALWAYS_INLINE uint8_t declareParameter(JSParseScope scope, JSParseIdentifier identifier)
    {
        auto& s = state();
        auto* ident = s.identifier(identifier);
        auto key = std::bit_cast<uintptr_t>(ident);
        auto result = s.environment(scope, JSParseEnvironmentKind::Declared).add(RefPtr<UniquedStringImpl> { ident });
        auto& entry = result.iterator->value;
        bool isDuplicate = !result.isNewEntry && entry.isParameter();
        bool isArguments = key == s.wellKnownKey(JSParseWellKnownName::arguments);
        bool isValid = !isDuplicate && key != s.wellKnownKey(JSParseWellKnownName::eval) && !isArguments && !s.isStrictModeReservedKey(key);
        entry.clearIsVar();
        entry.setIsParameter();
        s.nameSetAdd(s.mutableScope(scope), JSParseNameSetKind::DeclaredParameters, ident);
        return (isDuplicate ? declaredParameterDuplicate : 0) | (isArguments ? declaredParameterIsArguments : 0) | (isValid ? declaredParameterValidStrictMode : 0);
    }
    ALWAYS_INLINE bool isStrictModeReservedWord(JSParseIdentifier identifier) { auto& s = state(); return s.isStrictModeReservedKey(std::bit_cast<uintptr_t>(s.identifierOrNull(identifier))); }
    // The entry's traits, or std::nullopt when the environment has no entry for the name.
    ALWAYS_INLINE std::optional<uint16_t> environmentTraits(JSParseScope scope, JSParseEnvironmentKind kind, JSParseIdentifier identifier) { auto& s = state(); auto& environment = s.readEnvironment(scope, kind); auto iterator = environment.find(s.identifier(identifier)); return iterator == environment.end() ? std::nullopt : std::optional<uint16_t>(iterator->value.bits()); }
    ALWAYS_INLINE bool environmentContains(JSParseScope scope, JSParseEnvironmentKind kind, JSParseIdentifier identifier) { auto& s = state(); return s.readEnvironment(scope, kind).contains(s.identifier(identifier)); }
    ALWAYS_INLINE void environmentClearIsVar(JSParseScope scope, JSParseEnvironmentKind kind, JSParseIdentifier identifier) { auto& s = state(); auto& environment = s.environment(scope, kind); auto iterator = environment.find(s.identifier(identifier)); RELEASE_ASSERT(iterator != environment.end()); iterator->value.clearIsVar(); }
    ALWAYS_INLINE void environmentMarkAllAsCaptured(JSParseScope scope, JSParseEnvironmentKind kind) { state().environment(scope, kind).markAllVariablesAsCaptured(); }
    ALWAYS_INLINE unsigned environmentSize(JSParseScope scope, JSParseEnvironmentKind kind) { return state().readEnvironment(scope, kind).size(); }
    ALWAYS_INLINE void setHasAwaitUsingDeclaration(JSParseScope scope) { state().mutableScope(scope).lexicalVariables.setHasAwaitUsingDeclaration(); }
    ALWAYS_INLINE bool declarePrivateField(JSParseScope scope, JSParseIdentifier identifier) { auto& s = state(); return s.mutableScope(scope).lexicalVariables.declarePrivateField(RefPtr<UniquedStringImpl> { s.identifier(identifier) }).isNewEntry; }
    ALWAYS_INLINE bool declarePrivateMethod(JSParseScope scope, JSParseIdentifier identifier, bool isStatic) { auto& s = state(); auto& environment = s.mutableScope(scope).lexicalVariables; return environment.declarePrivateMethod(RefPtr<UniquedStringImpl> { s.identifier(identifier) }, isStatic ? PrivateNameEntry::Traits::IsStatic : PrivateNameEntry::Traits::None); }
    ALWAYS_INLINE JSParsePrivateDeclarationResult declarePrivateAccessor(JSParseScope scope, JSParseIdentifier identifier, bool isSetter, bool isStatic) { auto& s = state(); auto& environment = s.mutableScope(scope).lexicalVariables; RefPtr<UniquedStringImpl> name { s.identifier(identifier) }; auto staticTraits = isStatic ? PrivateNameEntry::Traits::IsStatic : PrivateNameEntry::Traits::None; return static_cast<JSParsePrivateDeclarationResult>(isSetter ? environment.declarePrivateSetter(name, staticTraits) : environment.declarePrivateGetter(name, staticTraits)); }
    ALWAYS_INLINE bool hasPrivateName(JSParseScope scope, JSParseIdentifier identifier) { auto& s = state(); return s.scope(scope).lexicalVariables.hasPrivateName(s.identifier(identifier)); }
    ALWAYS_INLINE bool nameSetAdd(JSParseScope scope, JSParseNameSetKind kind, JSParseIdentifier identifier) { auto& s = state(); return s.nameSetAdd(s.mutableScope(scope), kind, s.identifier(identifier)); }
    ALWAYS_INLINE bool nameSetContains(JSParseScope scope, JSParseNameSetKind kind, JSParseIdentifier identifier) { auto& s = state(); return s.nameSetContains(s.scope(scope), kind, s.identifier(identifier)); }
    ALWAYS_INLINE unsigned nameSetSize(JSParseScope scope, JSParseNameSetKind kind) { auto& s = state(); return s.nameSetSize(s.scope(scope), kind); }
    // m_usedVariables, the stack of sets of a scope's variable uses.
    ALWAYS_INLINE void pushUsedVariableSet(JSParseScope scope) { auto& storage = state().mutableScope(scope); storage.usedVariables.constructAndAppend(); storage.lastAddedUsedVariable = nullptr; }
    ALWAYS_INLINE void useVariable(JSParseScope scope, JSParseIdentifier identifier) { auto& s = state(); s.useVariable(s.mutableScope(scope), s.identifier(identifier)); }
    ALWAYS_INLINE bool usedVariablesContains(JSParseScope scope, JSParseIdentifier identifier) { auto& s = state(); return s.usedVariablesContains(s.scope(scope), s.identifier(identifier)); }
    ALWAYS_INLINE unsigned usedVariableSetCount(JSParseScope scope) { return state().scope(scope).usedVariables.size(); }
    ALWAYS_INLINE void revertToPreviousUsedVariables(JSParseScope scope, unsigned count) { auto& storage = state().mutableScope(scope); RELEASE_ASSERT(count <= storage.usedVariables.size()); storage.usedVariables.shrink(count); storage.lastAddedUsedVariable = nullptr; }
    void mergeIntoPreviousUsedVariables(JSParseScope scope, unsigned count) { state().mergeIntoPreviousUsedVariables(state().mutableScope(scope), count); }
    void markLastUsedVariablesSetAsCaptured(JSParseScope scope, unsigned from) { state().markLastUsedVariablesSetAsCaptured(state().mutableScope(scope), from); }
    // The container work of Scope.collectFreeVariables; the flags are the nested scope's Swift state.
    void collectFreeVariables(JSParseScope into, JSParseScope nested, bool shouldTrackClosedVariables, bool filterArguments, bool nestedIsFunctionBoundary, bool nestedIsLexicalScope) { state().collectFreeVariables(into, nested, shouldTrackClosedVariables, filterArguments, nestedIsFunctionBoundary, nestedIsLexicalScope); }
    void computeLexicallyCapturedVariablesAndPurgeCandidates(JSParseScope scope) { state().computeLexicallyCapturedVariablesAndPurgeCandidates(state().mutableScope(scope)); }
    void collectNonLocalCapturesFromParameterExpressions(JSParseScope scope) { state().collectNonLocalCapturesFromParameterExpressions(state().mutableScope(scope)); }
    ALWAYS_INLINE bool hasNonLocalCapturesFromParameterExpressions(JSParseScope scope) { return !state().scope(scope).nonLocalCapturesFromParameterExpressions.isEmpty(); }
    void finalizeSloppyModeFunctionHoisting(JSParseScope scope) { state().finalizeSloppyModeFunctionHoisting(state().mutableScope(scope)); }

    // The SourceProviderCache. A hit restores the item's used variables into the
    // scope's last set; Swift checks every offset of the item against the source before it moves the lexer.
    ALWAYS_INLINE bool hasFunctionCache() { return state().hasFunctionCache(); }
    std::optional<JSParseCachedFunction> findCachedFunction(JSParseScope scope, int32_t parametersStart) { return state().findCachedFunction(scope, parametersStart); }
    void recordCachedFunction(JSParseScope scope, const JSParseCachedFunction& record) { state().recordCachedFunction(scope, record); }
    void addRecordedCachedFunction(int32_t startOffset) { state().addRecordedCachedFunction(startOffset); }

    // The error message, which Swift assembles.
    ALWAYS_INLINE void appendErrorCharacters8(std::span<const uint8_t> characters NOESCAPE) { state().errorMessage().append(spanReinterpretCast<const Latin1Character>(characters)); }
    ALWAYS_INLINE void appendErrorCharacters16(std::span<const char16_t> characters NOESCAPE) { state().errorMessage().append(characters); }
    // A token's characters as an error message prints them (the lexer's own messages are built with makeString).
    ALWAYS_INLINE void appendPrintedErrorCharacters16(std::span<const char16_t> characters NOESCAPE) { appendParseErrorCharactersReplacingUnpairedSurrogates(state().errorMessage(), characters); }
    ALWAYS_INLINE void appendErrorIdentifier(JSParseIdentifier identifier)
    {
        auto& s = state();
        // A name is printed through a C string, which ends at the first NUL (a string export
        // name can hold one).
        StringView string { s.identifier(identifier) };
        if (size_t nul = string.find(static_cast<char16_t>(0)); nul != notFound)
            string = string.left(static_cast<unsigned>(nul));
        if (string.is8Bit())
            s.errorMessage().append(string);
        else
            appendParseErrorCharactersReplacingUnpairedSurrogates(s.errorMessage(), string.span16());
    }
    ALWAYS_INLINE void appendErrorNumber(int64_t number) { state().errorMessage().append(number); }
    ALWAYS_INLINE void clearErrorMessage() { state().errorMessage().clear(); }

    // ModuleScopeData and DebuggerParseData.
    ALWAYS_INLINE bool hasModuleScopeData() { return !!state().moduleScopeData(); }
    ALWAYS_INLINE bool moduleExportName(JSParseIdentifier name) { auto& s = state(); return s.checkedModuleScopeData().exportName(s.identifier(name)); }
    ALWAYS_INLINE void moduleExportBinding(JSParseIdentifier localName) { auto& s = state(); s.checkedModuleScopeData().exportBinding(s.identifier(localName)); }
    ALWAYS_INLINE void moduleExportBindingAs(JSParseIdentifier localName, JSParseIdentifier exportedName) { auto& s = state(); s.checkedModuleScopeData().exportBinding(s.identifier(localName), s.identifier(exportedName)); }
    ALWAYS_INLINE bool identifierHasUnpairedSurrogate(JSParseIdentifier identifier) { return hasUnpairedSurrogate(StringView { state().identifier(identifier) }); }
    // Marks the module's exported bindings that name a top-level declaration; returns the first that names none, or the null handle.
    JSParseIdentifier markExportedBindingsAsExported(JSParseScope scope) { return state().markExportedBindingsAsExported(scope); }
    // The first private name the scope uses that neither it nor the eval's parent scopes declare, or the null handle.
    JSParseIdentifier undeclaredPrivateName(JSParseScope scope) { return state().undeclaredPrivateName(scope); }
    unsigned usedPrivateNameCount(JSParseScope scope) { return state().usedPrivateNameCount(scope); }
    bool hasRecordedCacheParameters(JSParseScope scope) { return !!state().scope(scope).cacheRecord; }
    // Marks the scope's captured declared variables captured.
    void markCapturedVariablesAsCaptured(JSParseScope scope, bool allDeclaredVariablesAreCaptured) { state().markCapturedVariablesAsCaptured(scope, allDeclaredVariablesAreCaptured); }
    ALWAYS_INLINE bool hasDebuggerParseData() { return !!state().debuggerParseData(); }
    ALWAYS_INLINE void appendDebuggerPause(const JSTextPosition& position) { state().checkedDebuggerParseData().pausePositions.appendPause(position); }
    ALWAYS_INLINE void appendDebuggerEntry(const JSTextPosition& position) { state().checkedDebuggerParseData().pausePositions.appendEntry(position); }
    ALWAYS_INLINE void appendDebuggerLeave(const JSTextPosition& position) { state().checkedDebuggerParseData().pausePositions.appendLeave(position); }

    // The inputs of a reparse.
    void copyParentScopePrivateNames(JSParseScope scope) { state().copyParentScopePrivateNames(scope); }
    ALWAYS_INLINE unsigned classElementDefinitionCount() { return state().classElementDefinitionCount(); }
    // The class element definitions of a class field initializer reparse.
    ALWAYS_INLINE JSParseIdentifier classElementDefinitionIdentifier(unsigned i) { auto& s = state(); return s.addIdentifierOrNull(s.classElementDefinition(i).ident.impl()); }
    ALWAYS_INLINE JSParseClassElementKind classElementDefinitionKind(unsigned i) { return static_cast<JSParseClassElementKind>(state().classElementDefinition(i).kind); }
    ALWAYS_INLINE int32_t classElementDefinitionPosition(unsigned i) { return state().classElementDefinition(i).position.offset; }
    ALWAYS_INLINE std::optional<int32_t> classElementDefinitionInitializerPosition(unsigned i) { auto& position = state().classElementDefinition(i).initializerPosition; return position ? std::optional<int32_t>(position->offset) : std::nullopt; }
    ALWAYS_INLINE JSParseIdentifier makeClassBuiltinPrivateName(JSParseClassBuiltinName which)
    {
        auto& s = state();
        auto& names = s.vm().propertyNames->builtinNames();
        auto name = which == JSParseClassBuiltinName::StaticInitializerBlock ? names.staticInitializerBlockPrivateName() : which == JSParseClassBuiltinName::PrivateBrand ? names.privateBrandPrivateName() : names.privateClassBrandPrivateName();
        return s.addIdentifier(s.identifierArena().makeIdentifier(s.vm(), std::bit_cast<SymbolImpl*>(name.impl())));
    }

    // Shared C++: the stack limit, regular expression literals and the number conversions.
    ALWAYS_INLINE bool isSafeToRecurse() { return state().vm().isSafeToRecurse(); }
    // A regular expression literal: the RegExpCache holds only patterns that compiled, so a hit
    // skips the syntax check; otherwise the check's Yarr::ErrorCode, as its raw value (0: none), and its message.
    bool isRegularExpressionCached(JSParseIdentifier pattern, JSParseIdentifier flags) { return state().isRegularExpressionCached(pattern, flags); }
    uint8_t checkRegularExpressionSyntax(JSParseIdentifier pattern, JSParseIdentifier flags) { return state().checkRegularExpressionSyntax(pattern, flags); }
    void appendRegularExpressionErrorMessage(uint8_t errorCode) { state().appendRegularExpressionErrorMessage(errorCode); }
    ALWAYS_INLINE double parseDouble8(std::span<const uint8_t> characters NOESCAPE, size_t& parsedLength) { return WTF::parseDouble(spanReinterpretCast<const Latin1Character>(characters), parsedLength); }

    // The Swift tree builder's members (ASTBuilder.swift, ASTBuilderStatements.swift, ParsedRootSwift.swift): the
    // FunctionMetadataNodes and the environments the Swift tree refers to by their index in the parse's ParsedRootStorage.
    ALWAYS_INLINE uint32_t createRootFunctionMetadata(const JSTokenLocation& startLocation, const JSTokenLocation& endLocation, unsigned functionStart, int functionNameStart, int parametersStart, ImplementationVisibility implementationVisibility, LexicallyScopedFeatures lexicallyScopedFeatures, ConstructorKind constructorKind, SuperBinding superBinding, unsigned parameterCount, SourceParseMode mode, bool isArrowFunctionBodyExpression)
    {
        // In the storage's arena, not the parse's: the parsed root outlives the parser.
        auto& storage = state().rootStorage();
        auto& arena = storage.arena();
        return storage.addFunctionMetadata(*new (arena) FunctionMetadataNode(arena, startLocation, endLocation, functionStart, functionNameStart, parametersStart, implementationVisibility, lexicallyScopedFeatures, constructorKind, superBinding, parameterCount, mode, isArrowFunctionBodyExpression));
    }
    // The offsets reach SourceCode::subExpression: they must be ordered and inside the source. The node's start offset
    // is set in the same call: every node the Swift tree finishes is given one, from the token the node starts at.
    ALWAYS_INLINE void finishParsingFunctionMetadata(uint32_t metadata, unsigned openBrace, unsigned closeBrace, JSParseIdentifier name, FunctionMode mode, int startOffset)
    {
        auto& s = state();
        auto& node = s.rootFunctionMetadata(metadata);
        node.finishParsing(s.subExpression(openBrace, closeBrace), s.identifierOrNull(name), mode);
        node.setStartOffset(startOffset);
    }
    ALWAYS_INLINE void setFunctionMetadataStartOffset(uint32_t metadata, int offset) { state().rootFunctionMetadata(metadata).setStartOffset(offset); }
    ALWAYS_INLINE void setFunctionMetadataEndOffset(uint32_t metadata, int offset) { state().rootFunctionMetadata(metadata).setEndOffset(offset); }
    ALWAYS_INLINE int functionMetadataEndOffset(uint32_t metadata) { return state().rootFunctionMetadata(metadata).endOffset(); }
    ALWAYS_INLINE void setFunctionMetadataEcmaName(uint32_t metadata, JSParseIdentifier name) { auto& s = state(); s.rootFunctionMetadata(metadata).setEcmaName(s.identifier(name)); }
    ALWAYS_INLINE bool functionMetadataIsArrowFunctionBodyExpression(uint32_t metadata) { return state().rootFunctionMetadata(metadata).isArrowFunctionBodyExpression(); }
    ALWAYS_INLINE bool isSymbol(JSParseIdentifier identifier) { return state().identifier(identifier)->isSymbol(); }
    ALWAYS_INLINE std::optional<BytecodeIntrinsicEntry> lookUpBytecodeIntrinsic(JSParseIdentifier identifier) { auto& s = state(); return s.vm().bytecodeIntrinsicRegistry().lookup(s.identifier(identifier)); }
    ALWAYS_INLINE unsigned identifierLength(JSParseIdentifier identifier) { return state().identifier(identifier)->length(); }
    ALWAYS_INLINE bool identifierIsArguments(JSParseIdentifier identifier) { return identifierKey(identifier) == wellKnownKey(JSParseWellKnownName::arguments); }
    // The null handle is the empty environment, at storage index 0.
    ALWAYS_INLINE uint32_t adoptEnvironment(JSParseEnvironment environment) { auto& s = state(); return s.rootStorage().addEnvironment(s.takeEnvironment(environment)); }
    ALWAYS_INLINE bool environmentHasCapturedVariables(uint32_t environment) { return state().rootStorage().environment(environment).hasCapturedVariables(); }
    ALWAYS_INLINE uint32_t functionStackCount(JSParseFunctionStack stack) { return state().functionStack(stack).size(); }
    ALWAYS_INLINE uint32_t adoptFunctionStackEntry(JSParseFunctionStack stack, uint32_t index) { auto& s = state(); return s.rootStorage().addFunctionMetadata(*s.functionStack(stack)[index]); }
    JSParseRootScope adoptRootScope(JSParseScope scope) { return state().adoptRootScope(scope); }
    // A Swift tree's function declaration (ASTBuilder.appendFunctionDeclaration): appendFunction and, for a sloppy mode
    // hoisting candidate, addSloppyModeFunctionHoistingCandidate with no duplicate declaration check.
    ALWAYS_INLINE void appendRootFunctionMetadata(JSParseScope scope, uint32_t metadata, bool isSloppyModeHoistingCandidate)
    {
        auto& s = state();
        auto& node = s.rootFunctionMetadata(metadata);
        auto& storage = s.mutableScope(scope);
        storage.functionDeclarations.append(&node);
        if (isSloppyModeHoistingCandidate) {
            RELEASE_ASSERT(node.ident());
            storage.sloppyModeFunctionHoistingCandidates.add(&node, false);
        }
    }
    ALWAYS_INLINE uint32_t adoptRootFunction(uint32_t index) { auto& s = state(); return s.rootStorage().addFunctionMetadata(*s.rootFunction(index)); }
    ALWAYS_INLINE uint32_t addModuleScopeData() { auto& s = state(); return s.rootStorage().addModuleScopeData(s.takeModuleScopeData()); }

protected:
    JSParseFacadeBase() = default;

private:
    ALWAYS_INLINE State& state() { return static_cast<State&>(*this); }
};

// The C++ containers of one scope.
struct JSParseScopeStorage {
    WTF_MAKE_STRUCT_TZONE_ALLOCATED(JSParseScopeStorage);

    // Set by mutableScope and every other change; pushScope resets only a dirty storage.
    bool dirty { false };
    VariableEnvironment lexicalVariables;
    VariableEnvironment declaredVariables;
    UniquedStringImplPtrSet declaredParameters;
    UniquedStringImplPtrSet variablesBeingHoisted;
    UniquedStringImplPtrSet nonLocalCapturesFromParameterExpressions;
    HashSet<UniquedStringImpl*> closedVariableCandidates;
    HashMap<FunctionMetadataNode*, bool> sloppyModeFunctionHoistingCandidates; // The value: NeedsDuplicateDeclarationCheck::Yes.
    DeclarationStacks::FunctionStack functionDeclarations;
    Vector<UniquedStringImplPtrSet, 6> usedVariables;
    UniquedStringImpl* lastAddedUsedVariable { nullptr };
    // The cached function recorded for this scope: the scalars as Swift filled them, and the used variables that are free in
    // it (the first cacheFreeVariableCount) followed by its parameter expressions' non-local captures. popScope builds the
    // SourceProviderCacheItem from them directly.
    std::optional<JSParseCachedFunction> cacheRecord;
    Vector<UniquedStringImpl*, 8> cacheUsedVariables;
    unsigned cacheFreeVariableCount { 0 };

    // A default-constructed environment in place of environment: its map back in inline storage, as a fresh one's,
    // so later iteration order matches a fresh one's.
    static void resetEnvironment(VariableEnvironment& environment)
    {
        std::destroy_at(&environment);
        std::construct_at(&environment);
    }

    // Returns a reused storage to the state of a freshly made one. Each container becomes a default-constructed one
    // (no table, inline storage), so capacity and iteration order match a fresh storage's.
    // A clean storage is exactly a fresh one: no container was touched, and usedVariables holds the one empty set
    // pushScope gave it (every change to usedVariables or lastAddedUsedVariable sets dirty).
    NEVER_INLINE void reset()
    {
        dirty = false;
        resetEnvironment(lexicalVariables);
        resetEnvironment(declaredVariables);
        declaredParameters = UniquedStringImplPtrSet();
        variablesBeingHoisted = UniquedStringImplPtrSet();
        nonLocalCapturesFromParameterExpressions = UniquedStringImplPtrSet();
        closedVariableCandidates.clear();
        sloppyModeFunctionHoistingCandidates.clear();
        functionDeclarations.clear();
        usedVariables.shrink(0);
        lastAddedUsedVariable = nullptr;
        cacheRecord = std::nullopt;
        cacheUsedVariables.shrink(0);
        cacheFreeVariableCount = 0;
    }
};

// The state of one parse, on parseWithSwift's stack. Swift cannot import it (not copyable or movable), so it sees only the
// JSParseFacade base. Every table load checks its index (Vector's operator[] checks, and the node table checks the
// kind), so a handle that is not one this parse made traps; nothing is removed from the node and identifier tables
// before the parse ends, and a scope's slot is reused only for the next scope pushed at its depth.
class JSParseState final : public JSParseFacade {
    WTF_MAKE_NONCOPYABLE(JSParseState);
    WTF_MAKE_NONMOVABLE(JSParseState);
    WTF_FORBID_HEAP_ALLOCATION;
public:
    JSParseState(VM&, ParserArena&, const SourceCode&, const PrivateNameEnvironment* parentScopePrivateNames, const FixedVector<UnlinkedFunctionExecutable::ClassElementDefinition>* classElementDefinitions, DebuggerParseData*, bool isModule);
    ~JSParseState();

    VM& vm() { return m_vm; }
    ParserArena& arena() { return m_arena; }
    IdentifierArena& identifierArena() { return m_identifierArena; }
    StringBuilder& errorMessage() { return m_errorMessage; }
    ModuleScopeData* moduleScopeData() { return m_moduleScopeData.get(); }
    ModuleScopeData& checkedModuleScopeData()
    {
        RELEASE_ASSERT(m_moduleScopeData);
        return *m_moduleScopeData;
    }
    RefPtr<ModuleScopeData> takeModuleScopeData() { return WTF::move(m_moduleScopeData); }
    DebuggerParseData* debuggerParseData() { return m_debuggerParseData; }
    DebuggerParseData& checkedDebuggerParseData()
    {
        RELEASE_ASSERT(m_debuggerParseData);
        return *m_debuggerParseData;
    }
    const PrivateNameEnvironment* parentScopePrivateNames() { return m_parentScopePrivateNames; }
    unsigned classElementDefinitionCount() { return m_classElementDefinitions ? m_classElementDefinitions->size() : 0; }
    // An empty FixedVector has no storage, so its operator[] would dereference null: check the index here.
    const UnlinkedFunctionExecutable::ClassElementDefinition& classElementDefinition(unsigned i)
    {
        RELEASE_ASSERT(i < classElementDefinitionCount());
        return (*m_classElementDefinitions)[i];
    }
    bool hasFunctionCache() { return !!m_functionCache; }

    // The identifier table.
    JSParseIdentifier addIdentifier(UniquedStringImpl* identifier)
    {
        RELEASE_ASSERT(identifier);
        m_identifiers.append(identifier);
        return { static_cast<uint32_t>(m_identifiers.size() - 1) };
    }
    JSParseIdentifier addCachedShortIdentifier(uint32_t character)
    {
        auto* identifier = identifierArena().cachedShortIdentifier(character);
        if (!identifier || m_identifiers.size() == m_identifiers.capacity())
            return { };
        m_identifiers.append(identifier);
        return { static_cast<uint32_t>(m_identifiers.size() - 1) };
    }
    JSParseIdentifier addIdentifierOrNull(UniquedStringImpl* identifier) { return identifier ? addIdentifier(identifier) : JSParseIdentifier { }; }
    // The name of a handle that holds a non-null UniquedStringImpl*; both the null handle (index 0) and the
    // well-known nullIdentifier handle hold nullptr and trap here so nullptr can never enter hash tables or nodes
    // that require a non-null identifier.
    ALWAYS_INLINE UniquedStringImpl* identifier(JSParseIdentifier handle)
    {
        RELEASE_ASSERT(handle.index < m_identifiers.size());
        UniquedStringImpl* ident = m_identifiers[handle.index];
        RELEASE_ASSERT(ident);
        return ident;
    }
    ALWAYS_INLINE UniquedStringImpl* identifierOrNull(JSParseIdentifier handle)
    {
        RELEASE_ASSERT(handle.index < m_identifiers.size());
        return m_identifiers[handle.index];
    }
    uintptr_t wellKnownKey(JSParseWellKnownName name) { return m_wellKnownKeys[static_cast<size_t>(name)]; }
    // Parser.h's isStrictModeReservedWord: its nine names, by key.
    bool isStrictModeReservedKey(uintptr_t key)
    {
        return key == wellKnownKey(JSParseWellKnownName::implementsKeyword) || key == wellKnownKey(JSParseWellKnownName::interfaceKeyword)
            || key == wellKnownKey(JSParseWellKnownName::letKeyword) || key == wellKnownKey(JSParseWellKnownName::packageKeyword)
            || key == wellKnownKey(JSParseWellKnownName::privateKeyword) || key == wellKnownKey(JSParseWellKnownName::protectedKeyword)
            || key == wellKnownKey(JSParseWellKnownName::publicKeyword) || key == wellKnownKey(JSParseWellKnownName::staticKeyword)
            || key == wellKnownKey(JSParseWellKnownName::yieldKeyword);
    }

    // The containers taken for nodes, each consumed once.
    JSParseEnvironment addEnvironment(VariableEnvironment&& environment)
    {
        m_environments.append(makeUnique<VariableEnvironment>(WTF::move(environment)));
        return { static_cast<uint32_t>(m_environments.size() - 1) };
    }
    // The null handle is the empty container of a node that takes none (a function body's block, for one).
    // By value: one forwarder (createClassExpr) takes two environments, which must not share a slot.
    VariableEnvironment takeEnvironment(JSParseEnvironment handle)
    {
        if (!handle.index)
            return { };
        auto& slot = m_environments[handle.index];
        RELEASE_ASSERT(slot);
        return WTF::move(*std::exchange(slot, nullptr));
    }
    JSParseFunctionStack addFunctionStack(DeclarationStacks::FunctionStack&& stack)
    {
        m_functionStacks.append(makeUnique<DeclarationStacks::FunctionStack>(WTF::move(stack)));
        return { static_cast<uint32_t>(m_functionStacks.size() - 1) };
    }
    // The Swift tree builder's (temporary glue until the facade's node half goes): the stack a function stack handle
    // holds, read in place, and the storage a Swift parse fills.
    DeclarationStacks::FunctionStack& functionStack(JSParseFunctionStack handle)
    {
        auto& slot = m_functionStacks[handle.index];
        RELEASE_ASSERT(slot);
        return *slot;
    }
    // Inline in every facade member that reads the storage; only its creation, once per parse, is a call.
    ALWAYS_INLINE ParsedRootStorage& rootStorage()
    {
        if (!m_rootStorage) [[unlikely]]
            createRootStorage();
        return *m_rootStorage;
    }
    NEVER_INLINE void createRootStorage()
    {
        m_rootStorage = makeUnique<ParsedRootStorage>();
        m_rootStorage->addEnvironment({ }); // Index 0: the null handle's empty environment.
    }
    // A Swift tree's parse gives the state the storage whose arena it was made with.
    void adoptRootStorage(std::unique_ptr<ParsedRootStorage> storage)
    {
        RELEASE_ASSERT(!m_rootStorage && storage);
        m_rootStorage = WTF::move(storage);
        m_rootStorage->addEnvironment({ }); // Index 0: the null handle's empty environment.
    }
    std::unique_ptr<ParsedRootStorage> takeRootStorage()
    {
        rootStorage().adoptIdentifiers(WTF::move(m_identifiers));
        return WTF::move(m_rootStorage);
    }
    FunctionMetadataNode& rootFunctionMetadata(uint32_t index) { return rootStorage().functionMetadata(index); }
    FunctionMetadataNode* rootFunction(uint32_t index) { return m_rootFunctions[index]; }
    SourceCode subExpression(unsigned openBrace, unsigned closeBrace)
    {
        RELEASE_ASSERT(openBrace <= closeBrace && closeBrace <= m_sourceEndOffset);
        return m_source.subExpression(openBrace, closeBrace);
    }
    JSParseRootScope adoptRootScope(JSParseScope);

    // Scopes.
    JSParseScope pushScope()
    {
        // Slot 0 is the null handle's. The storages live until the parse ends; depth picks the live ones.
        size_t index = m_scopeDepth++;
        // The first push at a depth makes the slot and its storage: out of line, so that the common push keeps no frame for them.
        if (index == m_scopes.size()) [[unlikely]]
            return pushNewScope(index);
        auto& slot = m_scopes[index];
        if (!slot) [[unlikely]]
            return pushNewScope(index);
        if (slot->dirty) {
            slot->reset();
            slot->usedVariables.constructAndAppend();
        }
        return { static_cast<uint32_t>(index) };
    }
    // The bits of popScope's flags, which Swift's PopScopeFlags (ParserScopeStack.swift) spells the same.
    static constexpr uint8_t popMarkLexicalVariablesCaptured = 1 << 0;
    static constexpr uint8_t popTrackClosedVariables = 1 << 1;
    static constexpr uint8_t popFilterArguments = 1 << 2;
    static constexpr uint8_t popNestedIsFunctionBoundary = 1 << 3;
    static constexpr uint8_t popNestedIsLexicalScope = 1 << 4;
    static constexpr uint8_t popIsSimpleCatchParameterScope = 1 << 5;
    static constexpr uint8_t popTakeContainers = 1 << 6;
    static constexpr uint8_t popQueryUsesArguments = 1 << 7;
    // Pops the last live scope, nested, whose parent is the one below it: finalizes its lexical environment, moves its free
    // variables and Annex B candidates to the parent, takes its containers for a node, and releases the storage.
    JSParsePoppedScope popScope(JSParseScope nested, JSParseScope parent, uint8_t flags);
    // scope()'s check alone, for a caller that needs no storage.
    void checkLiveScope(JSParseScope handle) { scope(handle); }
    // Traps unless the handle is a live scope (1 <= index < m_scopeDepth); the unsigned subtraction makes 0 fail the same compare.
    ALWAYS_INLINE JSParseScopeStorage& scope(JSParseScope handle)
    {
        RELEASE_ASSERT(handle.index - 1 < m_scopeDepth - 1);
        return *m_scopes[handle.index];
    }
    // scope() for a caller that may change the storage: it must not skip the reset of the next push.
    ALWAYS_INLINE JSParseScopeStorage& mutableScope(JSParseScope handle)
    {
        auto& storage = scope(handle);
        storage.dirty = true;
        return storage;
    }
    ALWAYS_INLINE VariableEnvironment& readEnvironment(JSParseScope handle, JSParseEnvironmentKind kind)
    {
        auto& storage = scope(handle);
        return kind == JSParseEnvironmentKind::Lexical ? storage.lexicalVariables : storage.declaredVariables;
    }
    ALWAYS_INLINE VariableEnvironment& environment(JSParseScope handle, JSParseEnvironmentKind kind)
    {
        auto& storage = mutableScope(handle);
        return kind == JSParseEnvironmentKind::Lexical ? storage.lexicalVariables : storage.declaredVariables;
    }
    std::unique_ptr<JSParseScopeStorage> takeRootScope(JSParseScope);
    void setTraits(VariableEnvironmentEntry&, uint16_t traits);
    bool nameSetAdd(JSParseScopeStorage&, JSParseNameSetKind, UniquedStringImpl*);
    bool nameSetContains(JSParseScopeStorage&, JSParseNameSetKind, UniquedStringImpl*);
    unsigned nameSetSize(JSParseScopeStorage&, JSParseNameSetKind);
    void useVariable(JSParseScopeStorage& storage, UniquedStringImpl* impl)
    {
        if (impl == storage.lastAddedUsedVariable)
            return;
        storage.lastAddedUsedVariable = impl;
        storage.usedVariables.last().add(impl);
    }
    bool usedVariablesContains(JSParseScopeStorage&, UniquedStringImpl*);
    void mergeIntoPreviousUsedVariables(JSParseScopeStorage&, unsigned count);
    void markLastUsedVariablesSetAsCaptured(JSParseScopeStorage&, unsigned from);
    void collectFreeVariables(JSParseScope into, JSParseScope nested, bool shouldTrackClosedVariables, bool filterArguments, bool nestedIsFunctionBoundary, bool nestedIsLexicalScope);
    void collectFreeVariables(JSParseScopeStorage& into, JSParseScopeStorage& nested, bool shouldTrackClosedVariables, bool filterArguments, bool nestedIsFunctionBoundary, bool nestedIsLexicalScope);
    void computeLexicallyCapturedVariablesAndPurgeCandidates(JSParseScopeStorage&);
    void collectNonLocalCapturesFromParameterExpressions(JSParseScopeStorage&);
    void finalizeSloppyModeFunctionHoisting(JSParseScopeStorage&);
    void bubbleSloppyModeFunctionHoistingCandidates(JSParseScopeStorage& from, JSParseScopeStorage& into, bool isSimpleCatchParameterScope);
    std::optional<JSParseCachedFunction> findCachedFunction(JSParseScope, int32_t parametersStart);
    void recordCachedFunction(JSParseScope, const JSParseCachedFunction&);
    void addRecordedCachedFunction(int32_t startOffset);
    JSParseIdentifier markExportedBindingsAsExported(JSParseScope);
    JSParseIdentifier undeclaredPrivateName(JSParseScope);
    unsigned usedPrivateNameCount(JSParseScope);
    void markCapturedVariablesAsCaptured(JSParseScope, bool allDeclaredVariablesAreCaptured);
    void copyParentScopePrivateNames(JSParseScope);
    bool isRegularExpressionCached(JSParseIdentifier pattern, JSParseIdentifier flags);
    uint8_t checkRegularExpressionSyntax(JSParseIdentifier pattern, JSParseIdentifier flags);
    void appendRegularExpressionErrorMessage(uint8_t errorCode);

private:
    // pushScope's first push at a depth: the slot (when the depth is new) and the storage.
    NEVER_INLINE JSParseScope pushNewScope(size_t index);
    // popScope's scope with a recorded cached function: the item the parser adds to the cache once the function is parsed.
    NEVER_INLINE void createRecordedCacheItem(JSParseScopeStorage&);

    VM& m_vm;
    ParserArena& m_arena;
    IdentifierArena& m_identifierArena;
    Vector<UniquedStringImpl*> m_identifiers;
    std::array<uintptr_t, static_cast<size_t>(JSParseWellKnownName::Count)> m_wellKnownKeys { }; // Each one's impl pointer.
    // The private names BuiltinNames returns by value, held here so that their well-known handles point at storage.
    Identifier m_callPrivateName;
    Identifier m_applyPrivateName;
    Vector<std::unique_ptr<JSParseScopeStorage>, 16> m_scopes; // Inline: the parse's block holds the first sixteen.
    size_t m_scopeDepth { 1 }; // The live scopes are m_scopes[1, m_scopeDepth).
    Vector<std::unique_ptr<VariableEnvironment>, 16> m_environments;
    Vector<std::unique_ptr<DeclarationStacks::FunctionStack>, 16> m_functionStacks;
    std::unique_ptr<SourceProviderCacheItem> m_recordedCacheItem;
    RefPtr<SourceProviderCache> m_functionCache;
    RefPtr<ModuleScopeData> m_moduleScopeData;
    DebuggerParseData* m_debuggerParseData;
    const PrivateNameEnvironment* m_parentScopePrivateNames;
    const FixedVector<UnlinkedFunctionExecutable::ClassElementDefinition>* m_classElementDefinitions;
    StringBuilder m_errorMessage;
    unsigned m_sourceEndOffset { 0 }; // The end of the SourceCode, in the provider's offsets (the offsets JSParseClassInfo carries).
    const SourceCode& m_source;
    std::unique_ptr<ParsedRootStorage> m_rootStorage; // The Swift tree builder's; created on its first use.
    DeclarationStacks::FunctionStack m_rootFunctions; // adoptRootScope's root function declarations.
};

static_assert(std::is_empty_v<JSParseFacade>);
static_assert(!std::is_polymorphic_v<JSParseFacade>);
static_assert(!std::is_default_constructible_v<JSParseFacade>);
static_assert(!std::is_copy_constructible_v<JSParseFacade>);
static_assert(!std::is_copy_assignable_v<JSParseFacade>);
static_assert(!std::is_move_assignable_v<JSParseFacade>);
static_assert(std::is_move_constructible_v<JSParseFacade>);
static_assert(!std::is_trivially_destructible_v<JSParseFacade>);

} // namespace JSC
