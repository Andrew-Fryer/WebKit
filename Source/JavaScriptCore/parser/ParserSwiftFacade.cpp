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

#include "config.h"
#include "Parser.h"

#include "BuiltinNames.h"
#include "BytecodeGeneratorContext.h"
#include "DecimalNumberScanner.h"
#include "JSBigIntSwiftDigits.h"
#include "JSCInlines.h"
#include "ParseHash.h"
#include "ParseInt.h"
#include "ParserSwiftFacadeInlines.h"
#include "RegExpCache.h"
#include "TemporalSwiftBoundary.h"
#include "VariableEnvironmentInlines.h"
#include "YarrFlags.h"
#include "YarrInterpreterSwiftTypes.h"
#include "YarrSyntaxChecker.h"
#include <unicode/uchar.h>
#include <wtf/DataLog.h>
#include <wtf/MonotonicTime.h>
#include <wtf/TZoneMallocInlines.h>
#include <wtf/unicode/CharacterNames.h>

#include "JSCSwift-Swift.h" // NOLINT(build/include_order)

namespace JSC {

// LexerNumbers.swift repeats this constant; a change here must change it there.
static_assert(maxMantissaDigitsForDecimalNumber == 19);

std::atomic<unsigned> globalParseCount { 0 };

void appendParseErrorCharactersReplacingUnpairedSurrogates(StringBuilder& builder, std::span<const char16_t> characters)
{
    for (size_t i = 0; i < characters.size(); ++i) {
        char16_t character = characters[i];
        if (!U16_IS_SURROGATE(character)) {
            builder.append(character);
            continue;
        }
        if (U16_IS_LEAD(character) && i + 1 < characters.size() && U16_IS_TRAIL(characters[i + 1])) {
            builder.append(character, characters[i + 1]);
            ++i;
            continue;
        }
        builder.append(replacementCharacter);
    }
}

bool isNonLatin1IdentifierStart(uint32_t character)
{
    return u_hasBinaryProperty(character, UCHAR_ID_START);
}

bool isNonLatin1IdentifierPart(uint32_t character)
{
    return u_hasBinaryProperty(character, UCHAR_ID_CONTINUE) || character == 0x200C || character == 0x200D;
}

double parseIntOverflow8(std::span<const uint8_t> characters NOESCAPE, int radix)
{
    return parseIntOverflow(spanReinterpretCast<const Latin1Character>(characters), radix);
}

WTF_MAKE_TZONE_ALLOCATED_IMPL(ModuleScopeData);
WTF_MAKE_TZONE_ALLOCATED_IMPL(ParsedRootStorage);
WTF_MAKE_TZONE_ALLOCATED_IMPL(JSParseScopeStorage);

void JSToken::dump(PrintStream& out) const
{
    out.print(*m_data.cooked);
}

// The longest source whose length sizes the node and identifier tables up front (32 MB and 16 MB reserved).
static constexpr size_t maximumReservedSourceLength = 4 * MB;

// Each trait with the VariableEnvironmentEntry setter that sets its bit; the JSParseState constructor checks (in Debug)
// that the bit the setter sets is the trait's value, which ParserScope.swift reads back from environmentTraits.
using JSParseTraitSetter = std::pair<JSParseVariableTrait, void (VariableEnvironmentEntry::*)()>;
static constexpr JSParseTraitSetter traitSetters[] = {
    { JSParseVariableTrait::Captured, &VariableEnvironmentEntry::setIsCaptured },
    { JSParseVariableTrait::Const, &VariableEnvironmentEntry::setIsConst },
    { JSParseVariableTrait::Var, &VariableEnvironmentEntry::setIsVar },
    { JSParseVariableTrait::Let, &VariableEnvironmentEntry::setIsLet },
    { JSParseVariableTrait::Exported, &VariableEnvironmentEntry::setIsExported },
    { JSParseVariableTrait::Imported, &VariableEnvironmentEntry::setIsImported },
    { JSParseVariableTrait::ImportedNamespace, &VariableEnvironmentEntry::setIsImportedNamespace },
    { JSParseVariableTrait::Function, &VariableEnvironmentEntry::setIsFunction },
    { JSParseVariableTrait::Parameter, &VariableEnvironmentEntry::setIsParameter },
    { JSParseVariableTrait::SloppyModeHoistedFunction, &VariableEnvironmentEntry::setIsSloppyModeHoistedFunction },
    { JSParseVariableTrait::PrivateField, &VariableEnvironmentEntry::setIsPrivateField },
    { JSParseVariableTrait::PrivateMethod, &VariableEnvironmentEntry::setIsPrivateMethod },
    { JSParseVariableTrait::PrivateGetter, &VariableEnvironmentEntry::setIsPrivateGetter },
    { JSParseVariableTrait::PrivateSetter, &VariableEnvironmentEntry::setIsPrivateSetter },
    { JSParseVariableTrait::FunctionDeclaration, &VariableEnvironmentEntry::setIsFunctionDeclaration },
    { JSParseVariableTrait::Using, &VariableEnvironmentEntry::setIsUsing },
};

JSParseState::JSParseState(VM& vm, ParserArena& arena, const SourceCode& source, const PrivateNameEnvironment* parentScopePrivateNames, const FixedVector<UnlinkedFunctionExecutable::ClassElementDefinition>* classElementDefinitions, DebuggerParseData* debuggerParseData, bool isModule)
    : m_vm(vm)
    , m_arena(arena)
    , m_identifierArena(arena.identifierArena())
    , m_functionCache(vm.addSourceProviderCache(source.provider()))
    , m_moduleScopeData(isModule ? RefPtr { ModuleScopeData::create() } : nullptr)
    , m_debuggerParseData(debuggerParseData)
    , m_parentScopePrivateNames(parentScopePrivateNames)
    , m_classElementDefinitions(classElementDefinitions)
    , m_sourceEndOffset(static_cast<unsigned>(source.endOffset()))
    , m_source(source)
{
    // The well-known names go before the parse's own.
    size_t reservedLength = std::min<size_t>(source.length(), maximumReservedSourceLength);
    // One identifier slot per two source characters up to maximumReservedSourceLength; above that the table grows as it fills.
    m_identifiers.reserveInitialCapacity(std::max<size_t>(256, reservedLength / 2));
    m_identifiers.append(nullptr);
    m_scopes.append(nullptr);
    m_environments.append(nullptr);
    m_functionStacks.append(nullptr);
    // The well-known names are identifier handles 1 to Count, in JSParseWellKnownName's order; each one's pointer
    // and key are stored in one pass, in place.
    auto& names = *vm.propertyNames;
    constexpr size_t wellKnownCount = static_cast<size_t>(JSParseWellKnownName::Count);
    m_identifiers.grow(1 + wellKnownCount);
    size_t wellKnownIndex = 0;
#define JSC_PARSER_SWIFT_STORE_WELL_KNOWN(expression) { \
        UniquedStringImpl* pointer = (expression).impl(); \
        m_identifiers[1 + wellKnownIndex] = pointer; \
        m_wellKnownKeys[wellKnownIndex] = std::bit_cast<uintptr_t>(pointer); \
        ++wellKnownIndex; \
    }
#define JSC_PARSER_SWIFT_STORE_KEYWORD(name) JSC_PARSER_SWIFT_STORE_WELL_KNOWN(names.name##Keyword)
#define JSC_PARSER_SWIFT_STORE_NAME(name) JSC_PARSER_SWIFT_STORE_WELL_KNOWN(names.name)
    JSC_COMMON_IDENTIFIERS_EACH_KEYWORD(JSC_PARSER_SWIFT_STORE_KEYWORD)
    JSC_PARSER_SWIFT_OTHER_NAMES(JSC_PARSER_SWIFT_STORE_NAME)
    JSC_PARSER_SWIFT_STORE_WELL_KNOWN(names.builtinNames().metaPublicName())
    JSC_PARSER_SWIFT_STORE_WELL_KNOWN(names.builtinNames().callPublicName())
    m_callPrivateName = names.builtinNames().callPrivateName();
    JSC_PARSER_SWIFT_STORE_WELL_KNOWN(m_callPrivateName)
    JSC_PARSER_SWIFT_STORE_WELL_KNOWN(names.builtinNames().applyPublicName())
    m_applyPrivateName = names.builtinNames().applyPrivateName();
    JSC_PARSER_SWIFT_STORE_WELL_KNOWN(m_applyPrivateName)
#undef JSC_PARSER_SWIFT_STORE_NAME
#undef JSC_PARSER_SWIFT_STORE_KEYWORD
#undef JSC_PARSER_SWIFT_STORE_WELL_KNOWN
    RELEASE_ASSERT(wellKnownIndex == wellKnownCount);
#if ASSERT_ENABLED
    for (auto [trait, setter] : traitSetters) {
        VariableEnvironmentEntry entry;
        (entry.*setter)();
        ASSERT(entry.bits() == static_cast<uint16_t>(trait));
    }
#endif
}

JSParseState::~JSParseState() = default;

JSParseScope JSParseState::pushNewScope(size_t index)
{
    if (index == m_scopes.size())
        m_scopes.append(nullptr);
    auto& slot = m_scopes[index];
    if (!slot) {
        slot = makeUnique<JSParseScopeStorage>();
        slot->usedVariables.constructAndAppend();
    }
    return { static_cast<uint32_t>(index) };
}

void JSParseState::createRecordedCacheItem(JSParseScopeStorage& storage)
{
    ASSERT(storage.cacheRecord);
    m_recordedCacheItem = SourceProviderCacheItem::create(*storage.cacheRecord, storage.cacheUsedVariables.span());
}

JSParsePoppedScope JSParseState::popScope(JSParseScope nestedHandle, JSParseScope parentHandle, uint8_t flags)
{
    // The nested scope is the last live one and the parent the one below it (the root, which is never popped, is the lowest).
    RELEASE_ASSERT(nestedHandle.index == m_scopeDepth - 1 && parentHandle.index == nestedHandle.index - 1);
    auto& nested = mutableScope(nestedHandle);
    auto& parent = mutableScope(parentHandle);

    // Scope::finalizeLexicalEnvironment.
    if (flags & popMarkLexicalVariablesCaptured)
        nested.lexicalVariables.markAllVariablesAsCaptured();
    else
        computeLexicallyCapturedVariablesAndPurgeCandidates(nested);

    collectFreeVariables(parent, nested, flags & popTrackClosedVariables, flags & popFilterArguments, flags & popNestedIsFunctionBoundary, flags & popNestedIsLexicalScope);

    if (!nested.sloppyModeFunctionHoistingCandidates.isEmpty())
        bubbleSloppyModeFunctionHoistingCandidates(nested, parent, flags & popIsSimpleCatchParameterScope);

    JSParsePoppedScope result;
    if (flags & popQueryUsesArguments)
        result.usesArguments = usedVariablesContains(nested, m_vm.propertyNames->arguments.impl());

    if (flags & popTakeContainers) {
        result.lexicalVariables = addEnvironment(WTF::move(nested.lexicalVariables));
        result.functionDeclarations = addFunctionStack(WTF::move(nested.functionDeclarations));
    }

    if (nested.cacheRecord) [[unlikely]]
        createRecordedCacheItem(nested);
    --m_scopeDepth;
    return result;
}

JSParseRootScope JSParseState::adoptRootScope(JSParseScope handle)
{
    auto scope = takeRootScope(handle);
    auto& storage = rootStorage();
    m_rootFunctions = WTF::move(scope->functionDeclarations);
    return { storage.addEnvironment(WTF::move(scope->declaredVariables)), storage.addEnvironment(WTF::move(scope->lexicalVariables)), static_cast<uint32_t>(m_rootFunctions.size()) };
}

std::unique_ptr<JSParseScopeStorage> JSParseState::takeRootScope(JSParseScope handle)
{
    RELEASE_ASSERT(handle.index);
    checkLiveScope(handle);
    return WTF::move(m_scopes[handle.index]);
}

void JSParseState::setTraits(VariableEnvironmentEntry& entry, uint16_t traits)
{
    // Unrolled, so that each setter is a direct call that inlines to one conditional OR.
#pragma clang loop unroll(full)
    for (auto [trait, setter] : traitSetters) {
        if (traits & static_cast<uint16_t>(trait))
            (entry.*setter)();
    }
    ASSERT((entry.bits() & traits) == traits);
}

bool JSParseState::nameSetAdd(JSParseScopeStorage& storage, JSParseNameSetKind kind, UniquedStringImpl* impl)
{
    switch (kind) {
    case JSParseNameSetKind::DeclaredParameters: return storage.declaredParameters.add(impl).isNewEntry;
    case JSParseNameSetKind::VariablesBeingHoisted: return storage.variablesBeingHoisted.add(impl).isNewEntry;
    case JSParseNameSetKind::ClosedVariableCandidates: return storage.closedVariableCandidates.add(impl).isNewEntry;
    }
    RELEASE_ASSERT_NOT_REACHED();
}

bool JSParseState::nameSetContains(JSParseScopeStorage& storage, JSParseNameSetKind kind, UniquedStringImpl* impl)
{
    switch (kind) {
    case JSParseNameSetKind::DeclaredParameters: return storage.declaredParameters.contains(impl);
    case JSParseNameSetKind::VariablesBeingHoisted: return storage.variablesBeingHoisted.contains(impl);
    case JSParseNameSetKind::ClosedVariableCandidates: return storage.closedVariableCandidates.contains(impl);
    }
    RELEASE_ASSERT_NOT_REACHED();
}

unsigned JSParseState::nameSetSize(JSParseScopeStorage& storage, JSParseNameSetKind kind)
{
    switch (kind) {
    case JSParseNameSetKind::DeclaredParameters: return storage.declaredParameters.size();
    case JSParseNameSetKind::VariablesBeingHoisted: return storage.variablesBeingHoisted.size();
    case JSParseNameSetKind::ClosedVariableCandidates: return storage.closedVariableCandidates.size();
    }
    RELEASE_ASSERT_NOT_REACHED();
}

bool JSParseState::usedVariablesContains(JSParseScopeStorage& storage, UniquedStringImpl* impl)
{
    for (auto& set : storage.usedVariables) {
        if (set.contains(impl))
            return true;
    }
    return false;
}

void JSParseState::mergeIntoPreviousUsedVariables(JSParseScopeStorage& storage, unsigned count)
{
    RELEASE_ASSERT(count);
    if (storage.usedVariables.size() <= count)
        return;
    auto& destinationSet = storage.usedVariables[count - 1];
    for (size_t index = count; index < storage.usedVariables.size(); ++index) {
        for (auto* impl : storage.usedVariables[index])
            destinationSet.add(impl);
    }
    RELEASE_ASSERT(count <= storage.usedVariables.size());
    storage.usedVariables.shrink(count);
    storage.lastAddedUsedVariable = nullptr;
}

void JSParseState::markLastUsedVariablesSetAsCaptured(JSParseScopeStorage& storage, unsigned from)
{
    for (size_t index = from; index < storage.usedVariables.size(); ++index) {
        for (auto* impl : storage.usedVariables[index])
            storage.closedVariableCandidates.add(impl);
    }
}

void JSParseState::collectFreeVariables(JSParseScope intoHandle, JSParseScope nestedHandle, bool shouldTrackClosedVariables, bool filterArguments, bool nestedIsFunctionBoundary, bool nestedIsLexicalScope)
{
    collectFreeVariables(mutableScope(intoHandle), scope(nestedHandle), shouldTrackClosedVariables, filterArguments, nestedIsFunctionBoundary, nestedIsLexicalScope);
}

void JSParseState::collectFreeVariables(JSParseScopeStorage& into, JSParseScopeStorage& nested, bool shouldTrackClosedVariables, bool filterArguments, bool nestedIsFunctionBoundary, bool nestedIsLexicalScope)
{
    auto& destinationSet = into.usedVariables.last();
    auto* argumentsOrNull = filterArguments ? m_vm.propertyNames->arguments.impl() : nullptr;
    bool doTrackClosedVariables = shouldTrackClosedVariables && (nestedIsFunctionBoundary || !nestedIsLexicalScope);
    auto propagate = [&](UniquedStringImpl* impl) {
        if (impl == argumentsOrNull)
            return;
        destinationSet.add(impl);
        if (doTrackClosedVariables)
            into.closedVariableCandidates.add(impl);
    };
    if (nested.cacheRecord) {
        for (auto* impl : nested.cacheUsedVariables.span().first(nested.cacheFreeVariableCount))
            propagate(impl);
    } else {
        for (auto& set : nested.usedVariables) {
            for (auto* impl : set) {
                if (!nested.declaredVariables.contains(impl) && !nested.lexicalVariables.contains(impl))
                    propagate(impl);
            }
        }
    }
    if (shouldTrackClosedVariables && !nestedIsFunctionBoundary && nested.closedVariableCandidates.size())
        into.closedVariableCandidates.addAll(nested.closedVariableCandidates);
}

void JSParseState::computeLexicallyCapturedVariablesAndPurgeCandidates(JSParseScopeStorage& storage)
{
    if (!storage.lexicalVariables.size() || !storage.closedVariableCandidates.size())
        return;
    for (auto* impl : storage.closedVariableCandidates)
        storage.lexicalVariables.markVariableAsCapturedIfDefined(impl);
    storage.closedVariableCandidates.removeIf([&](UniquedStringImpl* impl) {
        return storage.lexicalVariables.contains(impl);
    });
}

void JSParseState::collectNonLocalCapturesFromParameterExpressions(JSParseScopeStorage& storage)
{
    for (auto& set : storage.usedVariables) {
        for (auto* impl : set) {
            if (!storage.declaredParameters.contains(impl))
                storage.nonLocalCapturesFromParameterExpressions.add(impl);
        }
    }
}

void JSParseState::finalizeSloppyModeFunctionHoisting(JSParseScopeStorage& storage)
{
    for (auto& iterator : storage.sloppyModeFunctionHoistingCandidates) {
        FunctionMetadataNode* metadata = iterator.key;
        auto* function = metadata->ident();
        if (storage.lexicalVariables.contains(function))
            continue;
        auto addResult = storage.declaredVariables.add(function);
        if (addResult.isNewEntry)
            addResult.iterator->value.setIsSloppyModeHoistedFunction();
        else if (addResult.iterator->value.isParameter())
            continue;
        addResult.iterator->value.setIsVar();
        metadata->setIsSloppyModeHoistedFunction();
    }
}

void JSParseState::bubbleSloppyModeFunctionHoistingCandidates(JSParseScopeStorage& from, JSParseScopeStorage& into, bool isSimpleCatchParameterScope)
{
    for (auto& iterator : from.sloppyModeFunctionHoistingCandidates) {
        FunctionMetadataNode* metadata = iterator.key;
        if (!iterator.value || !from.lexicalVariables.contains(metadata->ident()) || isSimpleCatchParameterScope)
            into.sloppyModeFunctionHoistingCandidates.set(metadata, true);
    }
}

std::optional<JSParseCachedFunction> JSParseState::findCachedFunction(JSParseScope handle, int32_t parametersStart)
{
    const SourceProviderCacheItem* item = m_functionCache ? m_functionCache->get(parametersStart) : nullptr;
    if (!item)
        return std::nullopt;
    auto usedVariables = item->usedVariables();
    if (!usedVariables.empty()) {
        auto& destinationSet = mutableScope(handle).usedVariables.last();
        for (auto& variable : usedVariables)
            destinationSet.add(variable.get());
    } else
        checkLiveScope(handle);
    JSParseCachedFunction result;
    result.needsFullActivation = item->needsFullActivation;
    result.usesEval = item->usesEval;
    result.usesImportMeta = item->usesImportMeta;
    result.needsSuperBinding = item->needsSuperBinding;
    result.isBodyArrowExpression = item->isBodyArrowExpression;
    result.lastTokenStartOffset = item->lastTokenStartOffset;
    result.lastTokenEndOffset = item->lastTokenEndOffset;
    result.endFunctionOffset = item->endFunctionOffset;
    result.parameterCount = item->parameterCount;
    result.tokenType = item->endFunctionToken().m_type;
    result.innerArrowFunctionFeatures = static_cast<InnerArrowFunctionCodeFeatures>(item->innerArrowFunctionFeatures);
    result.lexicallyScopedFeatures = item->lexicallyScopedFeatures();
    result.constructorKind = static_cast<ConstructorKind>(item->constructorKind);
    result.expectedSuperBinding = static_cast<SuperBinding>(item->expectedSuperBinding);
    result.implementationVisibility = static_cast<ImplementationVisibility>(item->implementationVisibility);
    return result;
}

void JSParseState::recordCachedFunction(JSParseScope handle, const JSParseCachedFunction& record)
{
    auto& storage = mutableScope(handle);
    // The record is kept as Swift filled it, one copy; popScope builds the item from it. The used-variable list is sized once.
    storage.cacheRecord = record;
    size_t usedCount = storage.nonLocalCapturesFromParameterExpressions.size();
    for (auto& set : storage.usedVariables)
        usedCount += set.size();
    storage.cacheUsedVariables.shrink(0);
    storage.cacheUsedVariables.reserveCapacity(usedCount);
    for (auto& set : storage.usedVariables) {
        for (auto* impl : set) {
            if (!storage.declaredVariables.contains(impl) && !storage.lexicalVariables.contains(impl))
                storage.cacheUsedVariables.append(impl);
        }
    }
    storage.cacheFreeVariableCount = storage.cacheUsedVariables.size();
    for (auto* impl : storage.nonLocalCapturesFromParameterExpressions)
        storage.cacheUsedVariables.append(impl);
}

void JSParseState::addRecordedCachedFunction(int32_t startOffset)
{
    RELEASE_ASSERT(m_recordedCacheItem && m_functionCache);
    m_functionCache->add(startOffset, WTF::move(m_recordedCacheItem));
}

JSParseIdentifier JSParseState::markExportedBindingsAsExported(JSParseScope handle)
{
    auto& storage = mutableScope(handle);
    for (auto& entry : checkedModuleScopeData().exportedBindings()) {
        auto* uid = entry.key.get();
        auto declared = storage.declaredVariables.find(uid);
        if (declared != storage.declaredVariables.end() && declared->value.isVar()) {
            storage.declaredVariables.markVariableAsExported(uid);
            continue;
        }
        if (storage.lexicalVariables.contains(uid)) {
            storage.lexicalVariables.markVariableAsExported(uid);
            continue;
        }
        return addIdentifier(uid);
    }
    return { };
}

static ALWAYS_INLINE bool isParserPrivateFieldName(UniquedStringImpl* uid)
{
    return uid->length() && uid->at(0) == '#';
}

JSParseIdentifier JSParseState::undeclaredPrivateName(JSParseScope handle)
{
    auto& storage = scope(handle);
    for (auto& set : storage.usedVariables) {
        for (auto* impl : set) {
            if (!isParserPrivateFieldName(impl))
                continue;
            if (m_parentScopePrivateNames && m_parentScopePrivateNames->contains(impl))
                continue;
            if (storage.lexicalVariables.contains(impl))
                continue;
            return addIdentifier(impl);
        }
    }
    return { };
}

unsigned JSParseState::usedPrivateNameCount(JSParseScope handle)
{
    UniquedStringImplPtrSet usedPrivateNames;
    for (auto& set : scope(handle).usedVariables) {
        for (auto* impl : set) {
            if (isParserPrivateFieldName(impl))
                usedPrivateNames.add(impl);
        }
    }
    return usedPrivateNames.size();
}

void JSParseState::markCapturedVariablesAsCaptured(JSParseScope handle, bool allDeclaredVariablesAreCaptured)
{
    auto& storage = mutableScope(handle);
    IdentifierSet capturedVariables;
    if (allDeclaredVariablesAreCaptured) {
        for (auto& entry : storage.declaredVariables)
            capturedVariables.add(entry.key);
    } else {
        for (auto* impl : storage.closedVariableCandidates) {
            // We refer to declaredVariables here directly instead of a hasDeclaredVariable because we want to mark the callee as captured.
            if (storage.declaredVariables.contains(impl))
                capturedVariables.add(impl);
        }
    }
    for (auto& entry : capturedVariables)
        storage.declaredVariables.markVariableAsCaptured(entry.get());
}

void JSParseState::copyParentScopePrivateNames(JSParseScope handle)
{
    if (!m_parentScopePrivateNames)
        return;
    mutableScope(handle).lexicalVariables.addPrivateNamesFrom(m_parentScopePrivateNames);
}

bool JSParseState::isRegularExpressionCached(JSParseIdentifier pattern, JSParseIdentifier flags)
{
    auto parsedFlags = Yarr::parseFlags(StringView { identifier(flags) });
    return parsedFlags && m_vm.regExpCache()->lookup(m_vm, identifier(pattern), *parsedFlags);
}

uint8_t JSParseState::checkRegularExpressionSyntax(JSParseIdentifier pattern, JSParseIdentifier flags)
{
    return static_cast<uint8_t>(Yarr::checkSyntax(StringView { identifier(pattern) }, StringView { identifier(flags) }));
}

void JSParseState::appendRegularExpressionErrorMessage(uint8_t errorCode)
{
    m_errorMessage.append(Yarr::errorMessage(static_cast<Yarr::ErrorCode>(errorCode)));
}

template<class ParsedNode> static constexpr JSParseRootKind swiftParseRootKind()
{
    if constexpr (std::is_same_v<ParsedNode, ProgramNode>)
        return JSParseRootKind::Program;
    else if constexpr (std::is_same_v<ParsedNode, ModuleProgramNode>)
        return JSParseRootKind::ModuleProgram;
    else if constexpr (std::is_same_v<ParsedNode, EvalNode>)
        return JSParseRootKind::Eval;
    else {
        static_assert(std::is_same_v<ParsedNode, FunctionNode>);
        return JSParseRootKind::Function;
    }
}

static String swiftParseDirective(StringView characters, const std::optional<JSParseExtent>& extent)
{
    if (!extent)
        return String();
    return characters.substring(extent->start, extent->length).toString();
}

// Runs the Swift parser over the source, into the state's builder: a parsed root.
static JSParseResult runSwiftParse(JSParseState& state, const SourceCode& source, JSParseModes modes, const Identifier* calleeName, bool hasParentScopePrivateNames, JSParseRootKind rootKind)
{
    StringView characters = source.provider()->source();
    modes.startOffset = source.startOffset();
    modes.endOffset = source.endOffset();
    // The callee name is the caller's, so the parsed root keeps a copy, which the generator reads after the parse.
    modes.calleeName = calleeName && !calleeName->isNull() ? state.addIdentifier(state.rootStorage().keepIdentifier(*calleeName)) : JSParseIdentifier { };
    modes.rootKind = rootKind;
    modes.hasParentScopePrivateNames = hasParentScopePrivateNames;
    modes.useSourceProviderCache = Options::useSourceProviderCache();
    modes.exposePrivateIdentifiers = Options::exposePrivateIdentifiers();
    modes.useExplicitResourceManagement = Options::useExplicitResourceManagement();
    modes.useImportDefer = Options::useImportDefer();

    JSParseResult result = characters.is8Bit()
        ? JSCSwift::jscParse8(spanReinterpretCast<const uint8_t>(characters.span8()), modes, state)
        : JSCSwift::jscParse16(characters.span16(), modes, state);

    if (result.outcome == JSParseOutcome::Succeeded && !isFunctionParseMode(modes.parseMode)) {
        source.provider()->setSourceURLDirective(swiftParseDirective(characters, result.sourceURLDirective));
        source.provider()->setSourceMappingURLDirective(swiftParseDirective(characters, result.sourceMappingURLDirective));
    }
    return result;
}

// Makes the ParserError of a parse that did not succeed.
template<class ParsedNode>
static void setSwiftParseError(const SourceCode& source, JSParseState& state, const JSParseResult& result, ParserError& error)
{
    JSToken token;
    token.m_type = result.tokenType;
    token.m_startPosition = result.tokenStartPosition;
    token.m_endPosition = result.tokenEndPosition;

    if (result.outcome == JSParseOutcome::StackOverflow) {
        error = ParserError(ParserError::StackOverflow, ParserError::SyntaxErrorNone, token);
        return;
    }

    int errorLine = static_cast<int>(source.provider()->documentLineColumnForOffset(result.endOffset).line);
    String errorMessage = state.errorMessage().isEmpty() ? String() : state.errorMessage().toString();
    ParserError::SyntaxErrorType errorType = ParserError::SyntaxErrorIrrecoverable;
    if (token.m_type == EOFTOK)
        errorType = ParserError::SyntaxErrorRecoverable;
    else if (token.m_type & UnterminatedCanBeErrorTokenFlag) {
        // Treat multiline capable unterminated literals as recoverable.
        if (token.m_type == UNTERMINATED_MULTILINE_COMMENT_ERRORTOK || token.m_type == UNTERMINATED_TEMPLATE_LITERAL_ERRORTOK)
            errorType = ParserError::SyntaxErrorRecoverable;
        else
            errorType = ParserError::SyntaxErrorUnterminatedLiteral;
    }
    error = ParserError(std::is_same_v<ParsedNode, EvalNode> ? ParserError::EvalError : ParserError::SyntaxError, errorType, token, errorMessage, errorLine);
}

// Runs parse, a parse of source, with the parse count and the parse time the options ask for.
template<typename Parse>
static auto timeSwiftParse(const SourceCode& source, const Parse& parse)
{
    ASSERT(!source.provider()->source().isNull());

    MonotonicTime before;
    if (Options::reportParseTimes()) [[unlikely]]
        before = MonotonicTime::now();

    auto result = parse();

    if (Options::countParseTimes()) [[unlikely]]
        globalParseCount++;

    if (Options::reportParseTimes()) [[unlikely]] {
        MonotonicTime after = MonotonicTime::now();
        ParseHash hash(source);
        dataLogLn(result ? "Parsed #" : "Failed to parse #", hash.hashForCall(), "/#", hash.hashForConstruct(), " in ", (after - before).milliseconds(), " ms.");
    }

    return result;
}

template<class ParsedNode>
ParsedRoot<ParsedNode> parseWithSwift(VM& vm, const SourceCode& source, const JSParseModes& modes, const Identifier* calleeName, const PrivateNameEnvironment* parentScopePrivateNames, const FixedVector<UnlinkedFunctionExecutable::ClassElementDefinition>* classElementDefinitions, DebuggerParseData* debuggerParseData, ParserError& error)
{
    return timeSwiftParse(source, [&] {
        // The parse allocates in the storage's arena (the identifiers, the FunctionMetadataNodes), which the parsed
        // root owns: it outlives the parser.
        auto storage = makeUnique<ParsedRootStorage>();
        JSParseState state(vm, storage->arena(), source, parentScopePrivateNames, classElementDefinitions, debuggerParseData, isModuleParseMode(modes.parseMode));
        state.adoptRootStorage(WTF::move(storage));

        auto result = runSwiftParse(state, source, modes, calleeName, !!parentScopePrivateNames, swiftParseRootKind<ParsedNode>());
        if (result.outcome != JSParseOutcome::Succeeded) {
            setSwiftParseError<ParsedNode>(source, state, result, error);
            return ParsedRoot<ParsedNode>();
        }
        auto rootStorage = state.takeRootStorage();
        auto* singleFunctionExpression = result.singleFunctionExpression ? &rootStorage->functionMetadata(*result.singleFunctionExpression) : nullptr;
        auto* singleFunctionDeclaration = result.singleFunctionDeclaration ? &rootStorage->functionMetadata(*result.singleFunctionDeclaration) : nullptr;
        return ParsedRoot<ParsedNode>(result.rootHandle, result.rootInfo, WTF::move(rootStorage), singleFunctionExpression, singleFunctionDeclaration);
    });
}

template ParsedRoot<ProgramNode> parseWithSwift<ProgramNode>(VM&, const SourceCode&, const JSParseModes&, const Identifier*, const PrivateNameEnvironment*, const FixedVector<UnlinkedFunctionExecutable::ClassElementDefinition>*, DebuggerParseData*, ParserError&);
template ParsedRoot<ModuleProgramNode> parseWithSwift<ModuleProgramNode>(VM&, const SourceCode&, const JSParseModes&, const Identifier*, const PrivateNameEnvironment*, const FixedVector<UnlinkedFunctionExecutable::ClassElementDefinition>*, DebuggerParseData*, ParserError&);
template ParsedRoot<EvalNode> parseWithSwift<EvalNode>(VM&, const SourceCode&, const JSParseModes&, const Identifier*, const PrivateNameEnvironment*, const FixedVector<UnlinkedFunctionExecutable::ClassElementDefinition>*, DebuggerParseData*, ParserError&);
template ParsedRoot<FunctionNode> parseWithSwift<FunctionNode>(VM&, const SourceCode&, const JSParseModes&, const Identifier*, const PrivateNameEnvironment*, const FixedVector<UnlinkedFunctionExecutable::ClassElementDefinition>*, DebuggerParseData*, ParserError&);

void releaseParsedRoot(ParsedRootHandle handle)
{
    JSCSwift::jscReleaseParsedRoot(handle.index, handle.generation);
}

void releaseSpareParseArenas()
{
    JSCSwift::jscReleaseSpareParseArenas();
}

} // namespace JSC
