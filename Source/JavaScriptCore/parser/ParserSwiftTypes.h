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

// The values the C++ entry points (Parser.h) and the Swift parser (parser/ParserEntry.swift) exchange: handles, the
// modes of a parse, its result, and the small structs that cross with the facade (ParserSwiftFacadeInlines.h).
// Everything here is trivially copyable. A handle is an index into a per-parse table of ParserSwiftFacadeInlines.h's
// JSParseState; 0 is null, and every facade member checks a handle before it loads through it.

#pragma once

#include "ConstructorKind.h"
#include "ExecutableInfo.h"
#include "ImplementationVisibility.h"
#include "ParserModes.h"
#include "ParserTokens.h"
#include <cstdint>
#include <optional>
#include <span>

namespace JSC {

// ParserSwiftFacadeInlines.h's facade, which jscParse8/jscParse16 receive inout. Declared here so that a file including
// JSCSwift-Swift.h, which names it, needs only this header and not the ASTBuilder.
class JSParseState;
template<typename State> class JSParseFacadeBase;
using JSParseFacade = JSParseFacadeBase<JSParseState>;

// The characters of the whole provider; uint8_t is Latin1Character.
using JSParseInput8 = std::span<const uint8_t>;
using JSParseInput16 = std::span<const char16_t>;

// An identifier of the arena or the VM, a scope's C++ containers, and containers taken
// out of a scope for a node. Each kind is its own struct so that one cannot be passed for another. A scope handle is
// its depth on the stack of live scopes: the Swift parser's Scope holds it, and it is removed from the Swift stack when
// the scope is popped (a read through a ScopeRef checks its generation; a read by index into the live scope stack is
// bounds-checked).
struct JSParseIdentifier {
    uint32_t index { 0 };
};
struct JSParseScope {
    uint32_t index { 0 };
};
struct JSParseEnvironment {
    uint32_t index { 0 };
};
struct JSParseFunctionStack {
    uint32_t index { 0 };
};

// What JSParseState::popScope returns: the containers a node takes (null handles unless the pop was asked for them) and, for
// an arrow function's scope, whether its used variables held `arguments`.
struct JSParsePoppedScope {
    JSParseEnvironment lexicalVariables;
    JSParseFunctionStack functionDeclarations;
    bool usesArguments { false };
};

// What the parse makes: the ParsedNode type of the entry.
enum class JSParseRootKind : uint8_t { Program, ModuleProgram, Eval, Function };

// Everything a parse reads that is not in the facade, fixed for the parse.
// The module analyzer's side of the Swift walk over a module's declarations (jscAnalyzeModule, ParserEntry.swift),
// which Swift receives inout. The shape is JSParseFacade's: no data members, not copyable, a move constructor that
// crashes, and a user-provided destructor; every object of this type is a ModuleAnalyzer (ModuleAnalyzer.h), which
// the members reach with a static_cast. Identifiers are the parsed root's (ParsedRootStorage), checked on every read.
// A member that returns bool returns false when the declaration's import attributes fail, with the error recorded.
class __attribute__((swift_attr("~Sendable"))) JSModuleAnalysisSink {
public:
    JSModuleAnalysisSink(const JSModuleAnalysisSink&) = delete;
    JSModuleAnalysisSink& operator=(const JSModuleAnalysisSink&) = delete;
    [[noreturn]] JSModuleAnalysisSink(JSModuleAnalysisSink&&) { __builtin_trap(); }
    ~JSModuleAnalysisSink() { }

    // The root's variable environments and module scope data, which analyze() reads after the walk.
    void setRootEnvironments(uint32_t varDeclarations, uint32_t lexicalVariables, uint32_t moduleScopeData);
    // One import attribute of the next declaration.
    void appendAttribute(JSParseIdentifier key, JSParseIdentifier value);
    bool importDeclaration(JSParseIdentifier moduleName, bool isDeferred);
    void importSpecifier(JSParseIdentifier importedName, JSParseIdentifier localName);
    bool exportAllDeclaration(JSParseIdentifier moduleName);
    // `export { ... } from "mod"`; its specifiers follow. A named export without a module name records nothing here.
    bool exportNamedDeclaration(JSParseIdentifier moduleName);
    void exportSpecifier(JSParseIdentifier localName, JSParseIdentifier exportedName);

protected:
    JSModuleAnalysisSink() = default;
};

struct JSParseModes {
    uint32_t startOffset { 0 }; // SourceCode::startOffset(): where the lexer starts, in the provider's characters.
    uint32_t endOffset { 0 };
    std::optional<int32_t> functionConstructorParametersEndPosition; // The Function constructor's parse (isFunctionConstructor) only.
    JSParseIdentifier calleeName; // parse<FunctionNode>'s name: null for the other entries.
    JSParseRootKind rootKind { JSParseRootKind::Program };
    SourceParseMode parseMode { SourceParseMode::ProgramMode };
    JSParserScriptMode scriptMode { JSParserScriptMode::Classic };
    JSParserBuiltinMode builtinMode { JSParserBuiltinMode::NotBuiltin };
    LexicallyScopedFeatures lexicallyScopedFeatures { NoLexicallyScopedFeatures };
    FunctionMode functionMode { FunctionMode::None };
    SuperBinding superBinding { SuperBinding::NotNeeded };
    ConstructorKind constructorKind { ConstructorKind::None };
    ConstructorKind constructorKindForTopLevelFunctionExpressions { ConstructorKind::None };
    DerivedContextType derivedContextType { DerivedContextType::None };
    EvalContextType evalContextType { EvalContextType::None };
    ImplementationVisibility implementationVisibility { ImplementationVisibility::Public };
    bool isFunctionConstructor { false }; // parseFunctionForFunctionConstructor.
    bool isInsideOrdinaryFunction { false };
    bool hasParentScopePrivateNames { false };
    // Options.
    bool useSourceProviderCache { false }; // Read once, when the parse starts.
    bool exposePrivateIdentifiers { false };
    bool useExplicitResourceManagement { false };
    bool useImportDefer { false };
};

// A range of the provider's characters.
struct JSParseExtent {
    uint32_t start { 0 };
    uint32_t length { 0 };
};

// How a parse ended.
enum class JSParseOutcome : uint8_t { Succeeded, SyntaxError, StackOverflow };

// The Swift parser's tree for one parse: an index into the Swift table of arenas (ParsedRootSwift.swift). 0 is no tree.
// A released index is reused; the generation tells this parse's tree from a later one's in the same slot, so a handle
// kept past its release traps instead of naming another parse's tree.
struct ParsedRootHandle {
    uint32_t index { 0 };
    uint32_t generation { 0 };
};

// What the readers read of a root, filled in from the parse's result, so that no read crosses into Swift.
struct ParsedRootInfo {
    CodeFeatures features { NoFeatures };
    LexicallyScopedFeatures lexicallyScopedFeatures { NoLexicallyScopedFeatures };
    bool hasCapturedVariables { false };
    unsigned usedPrivateNameCount { 0 };
};

// What the Swift returns. On failure parseWithSwift makes the ParserError from the token fields and the facade's message.
struct JSParseResult {
    JSParseOutcome outcome { JSParseOutcome::SyntaxError };
    JSParseScope rootScope; // Its declared and lexical variables, function declarations and hoisted functions.
    CodeFeatures features { NoFeatures };
    InnerArrowFunctionCodeFeatures innerArrowFunctionFeatures { NoInnerArrowFunctionFeatures };
    LexicallyScopedFeatures lexicallyScopedFeatures { NoLexicallyScopedFeatures };
    uint32_t usedPrivateNameCount { 0 };
    uint32_t endOffset { 0 }; // The lexer's currentOffset() when the parse stopped: the end, or the error's offset.
    JSTokenLocation startLocation; // The first token's location: the ParsedNode's start.
    JSTokenType tokenType { EOFTOK };
    JSTextPosition tokenStartPosition;
    JSTextPosition tokenEndPosition;
    std::optional<JSParseExtent> sourceURLDirective;
    std::optional<JSParseExtent> sourceMappingURLDirective;
    // A tree's parse: the parsed root's handle, what its readers read, and the function
    // metadata (ParsedRootStorage indices) of a program that is one function expression or one function declaration.
    ParsedRootHandle rootHandle;
    ParsedRootInfo rootInfo;
    std::optional<uint32_t> singleFunctionExpression;
    std::optional<uint32_t> singleFunctionDeclaration;
};

// What a class produces: its name and source range.
struct JSParseClassInfo {
    JSParseIdentifier className;
    uint32_t startOffset { 0 };
    uint32_t endOffset { 0 };
};

// The scalar fields of a SourceProviderCacheItem the parser reads back on a hit, and the ones it records for a body
// it parsed (SourceProviderCacheItemCreationParameters) less the variables, which the facade takes from the scope.
struct JSParseCachedFunction {
    bool needsFullActivation { false };
    bool usesEval { false };
    bool usesImportMeta { false };
    bool needsSuperBinding { false };
    bool isBodyArrowExpression { false };
    unsigned lastTokenStartOffset { 0 };
    unsigned lastTokenEndOffset { 0 };
    unsigned endFunctionOffset { 0 };
    unsigned parameterCount { 0 };
    JSTokenType tokenType { CLOSEBRACE };
    InnerArrowFunctionCodeFeatures innerArrowFunctionFeatures { NoInnerArrowFunctionFeatures };
    LexicallyScopedFeatures lexicallyScopedFeatures { NoLexicallyScopedFeatures };
    ConstructorKind constructorKind { ConstructorKind::None };
    SuperBinding expectedSuperBinding { SuperBinding::NotNeeded };
    ImplementationVisibility implementationVisibility { ImplementationVisibility::Public };
};

} // namespace JSC
