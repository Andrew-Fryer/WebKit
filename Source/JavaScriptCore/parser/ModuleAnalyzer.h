/*
 * Copyright (C) 2015-2019 Apple Inc. All rights reserved.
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
 * THIS SOFTWARE IS PROVIDED BY APPLE INC. ``AS IS'' AND ANY
 * EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
 * IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR
 * PURPOSE ARE DISCLAIMED.  IN NO EVENT SHALL APPLE INC. OR
 * CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL,
 * EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO,
 * PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR
 * PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY
 * OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
 * (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
 * OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 */

#pragma once

#include "ErrorType.h"
#include "JSModuleRecord.h"
#include "ModuleMap.h"
#include "ParsedRoot.h"
#include <wtf/EnumeratedArray.h>
#include <wtf/SegmentedVector.h>

namespace JSC {

class JSModuleRecord;
class SourceCode;
class ScriptFetchParameters;

// Makes a module's record from its parsed root: the Swift walk over the module's declarations (jscAnalyzeModule,
// ParserEntry.swift) reports each through the JSModuleAnalysisSink base, and analyze() then adds the export
// entries of the module's variables.
class ModuleAnalyzer final : public JSModuleAnalysisSink {
    WTF_MAKE_NONCOPYABLE(ModuleAnalyzer);
    WTF_FORBID_HEAP_ALLOCATION;
public:
    ModuleAnalyzer(JSGlobalObject*, const Identifier& moduleKey, const SourceCode&, CodeFeatures);

    std::expected<JSModuleRecord*, std::tuple<ErrorType, String>> analyze(ParsedRoot<ModuleProgramNode>&);

private:
    friend class JSModuleAnalysisSink;

    JSModuleRecord* moduleRecord() { return m_moduleRecord; }
    const Identifier& identifier(JSParseIdentifier);
    void appendRequestedModule(const Identifier&, RefPtr<ScriptFetchParameters>&&, AbstractModuleRecord::ModulePhase = AbstractModuleRecord::ModulePhase::Evaluation);
    bool beginDeclaration(JSParseIdentifier moduleName, AbstractModuleRecord::ModulePhase);
    void exportVariable(ModuleScopeData&, const RefPtr<UniquedStringImpl>&, const VariableEnvironmentEntry&);

    VM& m_vm;
    JSModuleRecord* m_moduleRecord;
    ParsedRootStorage* m_storage { nullptr };
    EnumeratedArray<AbstractModuleRecord::ModulePhase, HashSet<ModuleMapKey, ModuleMapHash>, AbstractModuleRecord::ModulePhase::Defer> m_requestedModules;
    std::tuple<ErrorType, String> m_errorMessage;
    // The declaration being reported: its attributes, then its module name, phase and request type.
    Vector<std::pair<const Identifier*, const Identifier*>> m_attributes;
    const Identifier* m_moduleName { nullptr };
    // The declarations' names as Identifiers, which m_attributes and m_moduleName point to.
    SegmentedVector<Identifier, 8> m_identifiers;
    AbstractModuleRecord::ModulePhase m_phase { AbstractModuleRecord::ModulePhase::Evaluation };
    ScriptFetchParameters::Type m_moduleRequestType { ScriptFetchParameters::Type::JavaScript };
    uint32_t m_varDeclarations { 0 };
    uint32_t m_lexicalVariables { 0 };
    uint32_t m_moduleScopeData { 0 };
    bool m_hasRootEnvironments { false };
};

} // namespace JSC
