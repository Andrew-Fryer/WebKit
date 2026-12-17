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

#include "ModuleScopeData.h"
#include "ParserArena.h"
#include "ParserModes.h"
#include "ParserSwiftTypes.h"
#include "VariableEnvironment.h"
#include <wtf/Noncopyable.h>
#include <wtf/SegmentedVector.h>
#include <wtf/TZoneMalloc.h>
#include <wtf/Vector.h>

namespace JSC {

class EvalNode;
class FunctionMetadataNode;
class FunctionNode;
class ModuleProgramNode;
class ProgramNode;

// Frees the Swift arena of a handle; defined with the Swift parser's entry points (ParserSwiftFacade.cpp), which call
// the Swift release entry. A handle is released once: ParsedRoot's destructor is the only caller.
void releaseParsedRoot(ParsedRootHandle);

// Frees the arenas released parses left for later parses (at most two, ParsedRootSwift.swift);
// VM::shrinkFootprintWhenIdle calls it.
void releaseSpareParseArenas();

// The C++ state a parse leaves behind that the Swift tree refers to by index: the ParserArena, which owns the
// FunctionMetadataNodes and the identifiers, the function metadata table, and the variable environments the generator
// iterates (BytecodeGeneratorContext's environment snapshot). Indices are checked on every read.
class ParsedRootStorage {
    WTF_MAKE_NONCOPYABLE(ParsedRootStorage);
    WTF_MAKE_TZONE_ALLOCATED(ParsedRootStorage);
public:
    ParsedRootStorage() = default;
    ~ParsedRootStorage() { }

    ParserArena& arena() { return m_arena; }
    uint32_t addFunctionMetadata(FunctionMetadataNode& node)
    {
        m_functionMetadata.append(&node);
        return m_functionMetadata.size() - 1;
    }
    FunctionMetadataNode& functionMetadata(uint32_t index) { return *m_functionMetadata[index]; }
    uint32_t addEnvironment(VariableEnvironment&& environment)
    {
        m_environments.append(WTF::move(environment));
        return m_environments.size() - 1;
    }
    VariableEnvironment& environment(uint32_t index) { return m_environments[index]; }
    uint32_t addModuleScopeData(RefPtr<ModuleScopeData>&& data)
    {
        RELEASE_ASSERT(data);
        m_moduleScopeData.append(WTF::move(data));
        return m_moduleScopeData.size() - 1;
    }
    ModuleScopeData& moduleScopeData(uint32_t index) { return *m_moduleScopeData[index]; }
    // The parse's identifier table (JSParseIdentifier indices), which the generator reads names through; the
    // identifiers' strings are held by the arena.
    void adoptIdentifiers(Vector<UniquedStringImpl*>&& identifiers) { m_identifiers = WTF::move(identifiers); }
    // Index 0, the null handle, is nullptr.
    UniquedStringImpl* identifierOrNull(uint32_t index) { return m_identifiers[index]; }
    // A reference to the string of an identifier the caller of the parse owns (the callee name), which the table may then point to.
    UniquedStringImpl* keepIdentifier(const Identifier& identifier)
    {
        RELEASE_ASSERT(identifier.impl());
        m_keptIdentifiers.append(*identifier.impl());
        return m_keptIdentifiers.last().ptr();
    }

private:
    ParserArena m_arena;
    Vector<FunctionMetadataNode*> m_functionMetadata;
    Vector<VariableEnvironment> m_environments;
    Vector<RefPtr<ModuleScopeData>> m_moduleScopeData;
    Vector<UniquedStringImpl*> m_identifiers;
    Vector<Ref<UniquedStringImpl>, 1> m_keptIdentifiers; // Holds the strings the table points to.
};

// The result of parse<Root>, in place of std::unique_ptr<Root>: Root is one of the four root types, which name what
// the tree is and which generate entry takes it (BytecodeGeneratorContext.h). It owns the Swift arena through its
// handle and the C++ state the tree refers to. Movable, so parse<> can return it; a moved-from root owns nothing.
template<typename Root>
class ParsedRoot {
    WTF_MAKE_NONCOPYABLE(ParsedRoot);
    static_assert(std::is_same_v<Root, ProgramNode> || std::is_same_v<Root, EvalNode> || std::is_same_v<Root, ModuleProgramNode> || std::is_same_v<Root, FunctionNode>);
public:
    ParsedRoot() = default;
    ParsedRoot(ParsedRootHandle handle, const ParsedRootInfo& info, std::unique_ptr<ParsedRootStorage> storage, FunctionMetadataNode* singleFunctionExpression, FunctionMetadataNode* singleFunctionDeclaration)
        : m_handle(handle)
        , m_info(info)
        , m_storage(WTF::move(storage))
        , m_singleFunctionExpression(singleFunctionExpression)
        , m_singleFunctionDeclaration(singleFunctionDeclaration)
    {
        RELEASE_ASSERT(m_handle.index && m_storage);
    }
    ParsedRoot(ParsedRoot&& other)
        : m_handle(std::exchange(other.m_handle, { }))
        , m_info(other.m_info)
        , m_storage(WTF::move(other.m_storage))
        , m_singleFunctionExpression(std::exchange(other.m_singleFunctionExpression, nullptr))
        , m_singleFunctionDeclaration(std::exchange(other.m_singleFunctionDeclaration, nullptr))
    {
    }
    ParsedRoot& operator=(ParsedRoot&&) = delete;
    ~ParsedRoot()
    {
        if (m_handle.index)
            releaseParsedRoot(m_handle);
    }

    explicit operator bool() const { return !!m_handle.index; }
    ParsedRootHandle handle() const { return m_handle; }
    ParsedRootStorage& storage() { RELEASE_ASSERT(m_storage); return *m_storage; }

    CodeFeatures features() const { return m_info.features; }
    LexicallyScopedFeatures lexicallyScopedFeatures() const { return m_info.lexicallyScopedFeatures; }
    bool hasCapturedVariables() const { return m_info.hasCapturedVariables; }
    unsigned usedPrivateNameCount() const { return m_info.usedPrivateNameCount; }
    // A program that is one expression statement whose expression is a function expression (BuiltinExecutables), or
    // nullptr: singleStatement()'s reads, made by the parse.
    FunctionMetadataNode* singleFunctionExpression() const { return m_singleFunctionExpression; }
    // A program that is one function declaration (the Function constructor's), or nullptr.
    FunctionMetadataNode* singleFunctionDeclaration() const { return m_singleFunctionDeclaration; }

private:
    ParsedRootHandle m_handle;
    ParsedRootInfo m_info;
    std::unique_ptr<ParsedRootStorage> m_storage;
    FunctionMetadataNode* m_singleFunctionExpression { nullptr };
    FunctionMetadataNode* m_singleFunctionDeclaration { nullptr };
};

} // namespace JSC
