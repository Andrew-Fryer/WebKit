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

#include "config.h"
#include "ModuleAnalyzer.h"

#include "BytecodeGeneratorContext.h"
#include "IdentifierInlines.h"
#include "JSBigIntSwiftDigits.h"
#include "JSCJSValueInlines.h"
#include "JSGlobalObject.h"
#include "JSModuleRecord.h"
#include "ModuleScopeData.h"
#include "Options.h"
#include "StrongInlines.h"
#include "TemporalSwiftBoundary.h"
#include "YarrInterpreterSwiftTypes.h"
#include <wtf/text/MakeString.h>

// JSCSwift-Swift.h declares the whole module's Swift: JSBigInt's, the parser's, Temporal's and the Yarr interpreter's too.
#include "JSCSwift-Swift.h" // NOLINT(build/include_order)

namespace JSC {

ModuleAnalyzer::ModuleAnalyzer(JSGlobalObject* globalObject, const Identifier& moduleKey, const SourceCode& sourceCode, CodeFeatures features)
    : m_vm(globalObject->vm())
    , m_moduleRecord(JSModuleRecord::create(globalObject, m_vm, globalObject->moduleRecordStructure(), moduleKey, sourceCode, features))
{
}

void ModuleAnalyzer::appendRequestedModule(const Identifier& specifier, RefPtr<ScriptFetchParameters>&& attributes, AbstractModuleRecord::ModulePhase phase)
{
    ModuleMapKey key { specifier.impl(), attributes ? attributes->type() : ScriptFetchParameters::Type::JavaScript };
    if (m_requestedModules[phase].add(key).isNewEntry)
        moduleRecord()->appendRequestedModule(specifier, WTF::move(attributes), phase);
}

const Identifier& ModuleAnalyzer::identifier(JSParseIdentifier handle)
{
    RELEASE_ASSERT(m_storage);
    auto* result = m_storage->identifierOrNull(handle.index);
    RELEASE_ASSERT(result);
    m_identifiers.append(Identifier::fromUid(m_vm, result));
    return m_identifiers.last();
}

static std::expected<RefPtr<ScriptFetchParameters>, std::tuple<ErrorType, String>> tryCreateAttributes(VM& vm, std::span<const std::pair<const Identifier*, const Identifier*>> attributes)
{
    // https://tc39.es/proposal-import-attributes/#sec-AllImportAttributesSupported
    // Currently, only "type" is supported.
    std::optional<ScriptFetchParameters::Type> type;
    for (auto& [key, value] : attributes) {
        if (*key != vm.propertyNames->type)
            return makeUnexpected(std::tuple { ErrorType::SyntaxError, makeString("Import attribute \""_s, StringView(key->impl()), "\" is not supported"_s) });
    }

    for (auto& [key, value] : attributes) {
        if (*key == vm.propertyNames->type) {
            type = ScriptFetchParameters::parseType(value->impl());

            if (type == ScriptFetchParameters::Type::Text && !Options::useImportText())
                type = std::nullopt;
            else if (type == ScriptFetchParameters::Type::CSS && !Options::useCSSModuleScripts())
                type = std::nullopt;

            if (!type)
                return makeUnexpected(std::tuple { ErrorType::TypeError, makeString("Import attribute type \""_s, StringView(value->impl()), "\" is not valid"_s) });
        }
    }

    if (type)
        return RefPtr<ScriptFetchParameters>(ScriptFetchParameters::create(type.value()));
    return RefPtr<ScriptFetchParameters> { };
}

// Takes the declaration's attributes and requests its module: false, with the error recorded, if an attribute fails.
bool ModuleAnalyzer::beginDeclaration(JSParseIdentifier moduleName, AbstractModuleRecord::ModulePhase phase)
{
    auto result = tryCreateAttributes(m_vm, m_attributes.span());
    m_attributes.clear();
    if (!result) {
        m_errorMessage = WTF::move(result.error());
        return false;
    }
    m_moduleName = &identifier(moduleName);
    m_phase = phase;
    m_moduleRequestType = result.value() ? result.value()->type() : ScriptFetchParameters::Type::JavaScript;
    appendRequestedModule(*m_moduleName, WTF::move(result.value()), phase);
    return true;
}

static ModuleAnalyzer& analyzer(JSModuleAnalysisSink& sink)
{
    return static_cast<ModuleAnalyzer&>(sink);
}

void JSModuleAnalysisSink::setRootEnvironments(uint32_t varDeclarations, uint32_t lexicalVariables, uint32_t moduleScopeData)
{
    auto& self = analyzer(*this);
    self.m_varDeclarations = varDeclarations;
    self.m_lexicalVariables = lexicalVariables;
    self.m_moduleScopeData = moduleScopeData;
    self.m_hasRootEnvironments = true;
}

void JSModuleAnalysisSink::appendAttribute(JSParseIdentifier key, JSParseIdentifier value)
{
    auto& self = analyzer(*this);
    self.m_attributes.append({ &self.identifier(key), &self.identifier(value) });
}

bool JSModuleAnalysisSink::importDeclaration(JSParseIdentifier moduleName, bool isDeferred)
{
    return analyzer(*this).beginDeclaration(moduleName, isDeferred ? AbstractModuleRecord::ModulePhase::Defer : AbstractModuleRecord::ModulePhase::Evaluation);
}

void JSModuleAnalysisSink::importSpecifier(JSParseIdentifier importedName, JSParseIdentifier localName)
{
    auto& self = analyzer(*this);
    RELEASE_ASSERT(self.m_moduleName);
    auto& imported = self.identifier(importedName);
    self.moduleRecord()->addImportEntry(JSModuleRecord::ImportEntry {
        imported == self.m_vm.propertyNames->starNamespacePrivateName
            ? JSModuleRecord::ImportEntryType::Namespace : JSModuleRecord::ImportEntryType::Single,
        self.m_phase,
        self.m_moduleRequestType,
        *self.m_moduleName,
        imported,
        self.identifier(localName),
    });
}

bool JSModuleAnalysisSink::exportAllDeclaration(JSParseIdentifier moduleName)
{
    auto& self = analyzer(*this);
    if (!self.beginDeclaration(moduleName, AbstractModuleRecord::ModulePhase::Evaluation))
        return false;
    self.moduleRecord()->addStarExportEntry(*self.m_moduleName, self.m_moduleRequestType);
    return true;
}

bool JSModuleAnalysisSink::exportNamedDeclaration(JSParseIdentifier moduleName)
{
    return analyzer(*this).beginDeclaration(moduleName, AbstractModuleRecord::ModulePhase::Evaluation);
}

void JSModuleAnalysisSink::exportSpecifier(JSParseIdentifier localName, JSParseIdentifier exportedName)
{
    // export { v } from "mod"
    //
    // In this case, no local variable names are imported into the current module.
    // "v" indirectly points the binding in "mod".
    //
    // export * as v from "mod"
    //
    // If it is namespace export, we should use createNamespace.
    auto& self = analyzer(*this);
    RELEASE_ASSERT(self.m_moduleName);
    auto& local = self.identifier(localName);
    auto& exported = self.identifier(exportedName);
    if (local == self.m_vm.propertyNames->starNamespacePrivateName)
        self.moduleRecord()->addExportEntry(JSModuleRecord::ExportEntry::createNamespace(exported, *self.m_moduleName, self.m_moduleRequestType));
    else
        self.moduleRecord()->addExportEntry(JSModuleRecord::ExportEntry::createIndirect(exported, local, *self.m_moduleName, self.m_moduleRequestType));
}

void ModuleAnalyzer::exportVariable(ModuleScopeData& moduleScopeData, const RefPtr<UniquedStringImpl>& localName, const VariableEnvironmentEntry& variable)
{
    // In the parser, we already marked the variables as Exported and Imported.
    // By leveraging this information, we collect the information that is needed
    // to construct the module environment.
    //
    // I E
    //   * = exported module local variable
    // *   = imported binding
    //     = non-exported module local variable
    // * * = indirect exported binding
    //
    // One exception is namespace binding (like import * as ns from "mod").
    // This is annotated as an imported, but the actual binding is locate in the
    // current module.

    if (!variable.isExported())
        return;

    // Exported module local variable.
    if (!variable.isImported()) {
        for (auto& exportName : moduleScopeData.exportedBindings().get(localName.get()))
            moduleRecord()->addExportEntry(JSModuleRecord::ExportEntry::createLocal(Identifier::fromUid(m_vm, exportName.get()), Identifier::fromUid(m_vm, localName.get())));
        return;
    }

    std::optional<JSModuleRecord::ImportEntry> optionalImportEntry = moduleRecord()->tryGetImportEntry(localName.get());
    ASSERT(optionalImportEntry);
    const JSModuleRecord::ImportEntry& importEntry = *optionalImportEntry;

    if (variable.isImportedNamespace()) {
        // Exported namespace binding.
        // import * as namespace from "mod"
        // export { namespace }
        //
        // Sec 15.2.1.16.1 step 11-a-ii-2-b https://tc39.github.io/ecma262/#sec-parsemodule
        for (auto& exportName : moduleScopeData.exportedBindings().get(localName.get())) {
            if (importEntry.phase == AbstractModuleRecord::ModulePhase::Defer)
                moduleRecord()->addExportEntry(JSModuleRecord::ExportEntry::createLocal(Identifier::fromUid(m_vm, exportName.get()), Identifier::fromUid(m_vm, localName.get())));
            else
                moduleRecord()->addExportEntry(JSModuleRecord::ExportEntry::createNamespace(Identifier::fromUid(m_vm, exportName.get()), importEntry.moduleRequest, importEntry.moduleRequestType));
        }
        return;
    }

    // Indirectly exported binding.
    // import a from "mod"
    // export { a }
    for (auto& exportName : moduleScopeData.exportedBindings().get(localName.get()))
        moduleRecord()->addExportEntry(JSModuleRecord::ExportEntry::createIndirect(Identifier::fromUid(m_vm, exportName.get()), importEntry.importName, importEntry.moduleRequest, importEntry.moduleRequestType));
}



std::expected<JSModuleRecord*, std::tuple<ErrorType, String>> ModuleAnalyzer::analyze(ParsedRoot<ModuleProgramNode>& root)
{
    m_storage = &root.storage();
    // Traverse the module AST and collect
    // * Import entries
    // * Export entries that have FromClause (e.g. export { a } from "mod")
    // * Export entries that have star (e.g. export * from "mod")
    // * Aliased export names (e.g. export { a as b })
    if (!JSCSwift::jscAnalyzeModule(root.handle().index, root.handle().generation, *this))
        return makeUnexpected(WTF::move(m_errorMessage));

    // Based on the collected information, categorize export entries into 3 types.
    // 1. Local export entries
    //     This references the local variable in the current module.
    //     This variable should be allocated in the current module environment as a heap variable.
    //
    //     const variable = 20
    //     export { variable }
    //
    // 2. Namespace export entries
    //     This references the namespace object imported by some import entries.
    //     This variable itself should be allocated in the current module environment as a heap variable.
    //     But when the other modules attempt to resolve this export name in this module, this module
    //     should tell the link to the original module.
    //
    //     import * as namespace from "mod"
    //     export { namespace as mod }
    //
    // 3. Indirect export entries
    //     This references the imported binding name from the other module.
    //     This module environment itself should hold the pointer to (1) the original module and
    //     (2) the binding in the original module. The variable itself is allocated in the original
    //     module. This indirect binding is resolved when the CodeBlock resolves the references.
    //
    //     import mod from "mod"
    //     export { mod }
    //
    //     export { a } from "mod"
    //
    // And separeted from the above 3 types, we also collect the star export entries.
    //
    // 4. Star export entries
    //     This exports all the names from the specified external module as the current module's name.
    //
    //     export * from "mod"
    RELEASE_ASSERT(m_hasRootEnvironments);
    auto& moduleScopeData = m_storage->moduleScopeData(m_moduleScopeData);
    for (const auto& pair : m_storage->environment(m_varDeclarations))
        exportVariable(moduleScopeData, pair.key, pair.value);

    for (const auto& pair : m_storage->environment(m_lexicalVariables))
        exportVariable(moduleScopeData, pair.key, pair.value);

    m_moduleRecord->setHasTLA(root.features() & AwaitFeature);

    if (Options::dumpModuleRecord()) [[unlikely]]
        m_moduleRecord->dump();

    return m_moduleRecord;
}

} // namespace JSC
