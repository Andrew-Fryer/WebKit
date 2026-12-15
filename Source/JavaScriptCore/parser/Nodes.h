/*
 *  Copyright (C) 1999-2000 Harri Porten (porten@kde.org)
 *  Copyright (C) 2001 Peter Kelly (pmk@post.com)
 *  Copyright (C) 2003-2025 Apple Inc. All rights reserved.
 *  Copyright (C) 2007 Cameron Zwarich (cwzwarich@uwaterloo.ca)
 *  Copyright (C) 2007 Maks Orlovich
 *  Copyright (C) 2007 Eric Seidel <eric@webkit.org>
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

#pragma once

#include "ImplementationVisibility.h"
#include "ModuleScopeData.h"
#include "ParserArena.h"
#include "ParserModes.h"
#include "ParserTokens.h"
#include "SourceCode.h"
#include "SymbolTable.h"
#include "UnlinkedFunctionExecutable.h"
#include "VariableEnvironment.h"
#include <wtf/FixedVector.h>
#include <wtf/MathExtras.h>
#include <wtf/SmallSet.h>
namespace JSC {

    enum OpcodeID : unsigned;

    class FunctionMetadataNode;

    typedef SmallSet<UniquedStringImpl*> UniquedStringImplPtrSet;

    enum class Operator : uint8_t {
        Equal,
        PlusEq,
        MinusEq,
        MultEq,
        DivEq,
        PlusPlus,
        MinusMinus,
        BitAndEq,
        BitXOrEq,
        BitOrEq,
        ModEq,
        PowEq,
        CoalesceEq,
        OrEq,
        AndEq,
        LShift,
        RShift,
        URShift
    };
    
    enum class LogicalOperator : uint8_t {
        And,
        Or
    };

    enum FallThroughMode : uint8_t {
        FallThroughMeansTrue = 0,
        FallThroughMeansFalse = 1
    };
    inline FallThroughMode invert(FallThroughMode fallThroughMode) { return static_cast<FallThroughMode>(!fallThroughMode); }

    namespace DeclarationStacks {
        typedef Vector<FunctionMetadataNode*> FunctionStack;
    }

    struct SwitchInfo {
        enum class SwitchType : uint8_t { None, Immediate, Character, ImmediateList, CharacterList, String };
        uint32_t bytecodeOffset;
        SwitchType switchType;
    };

    enum class AssignmentContext : uint8_t {
        DeclarationStatement,
        ConstDeclarationStatement,
        UsingDeclarationStatement,
        AwaitUsingDeclarationStatement,
        AssignmentExpression
    };

    class ParserArenaFreeable {
    public:
        // ParserArenaFreeable objects are freed when the arena is deleted.
        // Destructors are not called. Clients must not call delete on such objects.
        void* operator new(size_t size, ParserArena& parserArena) { return parserArena.allocateFreeable(size); }
    };

    class ParserArenaDeletable {
    public:
        virtual ~ParserArenaDeletable() { }

        // ParserArenaDeletable objects are deleted when the arena is deleted.
        // Clients must not call delete directly on such objects.
        template<typename T> void* operator new(size_t size, ParserArena& parserArena) { return parserArena.allocateDeletable<T>(size); }
    };

#define JSC_MAKE_PARSER_ARENA_DELETABLE_ALLOCATED_IMPL(__classToNew) \
        void* operator new(size_t size, ParserArena& parserArena) \
        { \
            return ParserArenaDeletable::operator new<__classToNew>(size, parserArena); \
        }

#define JSC_MAKE_PARSER_ARENA_DELETABLE_ALLOCATED(__classToNew) \
    public: \
        JSC_MAKE_PARSER_ARENA_DELETABLE_ALLOCATED_IMPL(__classToNew) \
    private: \
        typedef int __thisIsHereToForceASemicolonAfterThisMacro UNUSED_TYPE_ALIAS

    class Node : public ParserArenaFreeable {
    protected:
        Node(const JSTokenLocation& location)
            : m_position(location.startOffset)
        {
        }

    public:
        virtual ~Node() { }

        int startOffset() const { return m_position.offset; }
        int endOffset() const { return m_endOffset; }
        const JSTextPosition& position() const LIFETIME_BOUND { return m_position; }
        void setEndOffset(int offset) { m_endOffset = offset; }
        void setStartOffset(int offset) { m_position.offset = offset; }

        bool needsDebugHook() const { return m_needsDebugHook; }
        void setNeedsDebugHook() { m_needsDebugHook = true; }

    protected:
        JSTextPosition m_position;
        int m_endOffset { -1 };
        bool m_needsDebugHook { false };
    };

    enum class ClassElementTag : uint8_t { No, Instance, Static, LastTag };

    // The kinds the Swift parser and generator name as JSC.PropertyNode.Type, JSC.DefineFieldNode.Type and
    // JSC.ImportDeclarationNode.ImportType; the nodes themselves are the Swift tree's (ASTExpressionNodes.swift, ASTStatementNodes.swift).
    struct PropertyNode {
        enum Type : uint16_t { Constant = 1, Getter = 2, Setter = 4, Computed = 8, Shorthand = 16, Spread = 32, PrivateField = 64, PrivateMethod = 128, PrivateSetter = 256, PrivateGetter = 512, Block = 1024 };
    };

    struct DefineFieldNode {
        enum class Type { Name, PrivateName, ComputedName };
    };

    struct ImportDeclarationNode {
        enum class ImportType : uint8_t {
            Normal,
            Deferred
        };
    };

    enum class DotType { Name, PrivateMember };

    class FunctionMetadataNode final : public ParserArenaDeletable, public Node {
        JSC_MAKE_PARSER_ARENA_DELETABLE_ALLOCATED(FunctionMetadataNode);
    public:
        FunctionMetadataNode(
            ParserArena&, const JSTokenLocation& start, const JSTokenLocation& end,
            unsigned functionStart,
            int functionNameStart, int parametersStart, ImplementationVisibility, LexicallyScopedFeatures,
            ConstructorKind, SuperBinding, unsigned parameterCount,
            SourceParseMode, bool isArrowFunctionBodyExpression);
        FunctionMetadataNode(
            const JSTokenLocation& start, const JSTokenLocation& end,
            unsigned functionStart,
            int functionNameStart, int parametersStart, ImplementationVisibility, LexicallyScopedFeatures,
            ConstructorKind, SuperBinding, unsigned parameterCount,
            SourceParseMode, bool isArrowFunctionBodyExpression);

        void dump(PrintStream&) const;

        void finishParsing(const SourceCode&, UniquedStringImpl*, FunctionMode);

        void overrideName(UniquedStringImpl* uid) { m_ident = uid; }
        UniquedStringImpl* ident() { return m_ident.get(); }
        void setEcmaName(UniquedStringImpl* uid) { m_ecmaName = uid; }
        UniquedStringImpl* ecmaName() { return m_ident ? m_ident.get() : m_ecmaName.get(); }

        void setPrivateBrandRequirement(PrivateBrandRequirement privateBrandRequirement) { m_privateBrandRequirement = static_cast<unsigned>(privateBrandRequirement); }
        PrivateBrandRequirement privateBrandRequirement() { return static_cast<PrivateBrandRequirement>(m_privateBrandRequirement); }

        FunctionMode functionMode() { return m_functionMode; }

        int functionNameStart() const { return m_functionNameStart; }
        unsigned functionStart() const { return m_functionStart; }
        int parametersStart() const { return m_parametersStart; }
        unsigned parameterCount() const { return m_parameterCount; }
        SourceParseMode parseMode() const { return m_parseMode; }

        const SourceCode& source() const LIFETIME_BOUND { return m_source; }
        const SourceCode& classSource() const LIFETIME_BOUND { return m_classSource; }
        void setClassSource(const SourceCode& source) { m_classSource = source; }

        int startStartOffset() const { return m_startStartOffset; }
        ImplementationVisibility implementationVisibility() const { return static_cast<ImplementationVisibility>(m_implementationVisibility); }
        LexicallyScopedFeatures lexicallyScopedFeatures() const { return m_lexicallyScopedFeatures; }
        SuperBinding superBinding() { return static_cast<SuperBinding>(m_superBinding); }
        ConstructorKind constructorKind() { return static_cast<ConstructorKind>(m_constructorKind); }
        bool isConstructorAndNeedsClassFieldInitializer() const { return m_needsClassFieldInitializer; }
        void setNeedsClassFieldInitializer(bool value)
        {
            ASSERT(!value || constructorKind() != ConstructorKind::None);
            m_needsClassFieldInitializer = value;
        }

        bool isSloppyModeHoistedFunction() const { return m_isSloppyModeHoistedFunction; }
        void setIsSloppyModeHoistedFunction() { m_isSloppyModeHoistedFunction = true; }

        bool isArrowFunctionBodyExpression() const { return m_isArrowFunctionBodyExpression; }

        bool operator==(const FunctionMetadataNode&) const;

    public:
        unsigned m_implementationVisibility : bitWidthOfImplementationVisibility;
        LexicallyScopedFeatures m_lexicallyScopedFeatures : bitWidthOfLexicallyScopedFeatures;
        unsigned m_superBinding : 1;
        unsigned m_constructorKind : 2;
        unsigned m_needsClassFieldInitializer : 1;
        unsigned m_isArrowFunctionBodyExpression : 1;
        unsigned m_isSloppyModeHoistedFunction : 1 { 0 };
        unsigned m_privateBrandRequirement : 1;
        SourceParseMode m_parseMode;
        FunctionMode m_functionMode;
        RefPtr<UniquedStringImpl> m_ident;
        RefPtr<UniquedStringImpl> m_ecmaName;
        unsigned m_functionStart;
        int m_functionNameStart;
        int m_parametersStart;
        SourceCode m_source;
        SourceCode m_classSource;
        int m_startStartOffset;
        unsigned m_parameterCount;
    };

} // namespace JSC
