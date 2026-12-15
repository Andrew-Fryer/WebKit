//  Copyright (C) 1999-2000 Harri Porten (porten@kde.org)
//  Copyright (C) 2001 Peter Kelly (pmk@post.com)
//  Copyright (C) 2003-2025 Apple Inc. All rights reserved.
//  Copyright (C) 2007 Cameron Zwarich (cwzwarich@uwaterloo.ca)
//  Copyright (C) 2007 Maks Orlovich
//  Copyright (C) 2007 Eric Seidel <eric@webkit.org>
//
//  This library is free software; you can redistribute it and/or
//  modify it under the terms of the GNU Library General Public
//  License as published by the Free Software Foundation; either
//  version 2 of the License, or (at your option) any later version.
//
//  This library is distributed in the hope that it will be useful,
//  but WITHOUT ANY WARRANTY; without even the implied warranty of
//  MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the GNU
//  Library General Public License for more details.
//
//  You should have received a copy of the GNU Library General Public License
//  along with this library; see the file COPYING.LIB.  If not, write to
//  the Free Software Foundation, Inc., 51 Franklin Street, Fifth Floor,
//  Boston, MA 02110-1301, USA.
//
// Copyright (C) 2026 Apple Inc. All rights reserved.

internal import JSCSwiftBoundary

// The roots of a parse (`ProgramNode`, `EvalNode`, `ModuleProgramNode` and `FunctionNode`, which share `ScopeNode`)
// and the parameters of a function. `FunctionMetadataNode` stays in C++ and is reached through its handle; the
// function, arrow function, method and class expressions are expression nodes.

/// A `ModuleScopeData` the parsed root holds: its index in the root's module scope table.
struct ModuleScopeDataHandle: Hashable, Sendable {
    let index: UInt32
}

/// One parameter: the pattern that binds it and the expression of its default value, if it has one.
struct ParameterNode {
    var pattern: PatternID
    var defaultValue: ExprID?
    var next: ParameterID?
}

/// A `FunctionParameters` while the parser is appending to it.
struct FunctionParameters {
    var first: ParameterID?
    var last: ParameterID?
    var count: UInt32 = 0
    var isSimpleParameterList = true
}

/// A finished `FunctionParameters`, laid out for indexed reads (`FunctionParameters::at`).
struct ParameterRange: Hashable, Sendable {
    var start: UInt32 = 0
    var count: UInt32 = 0
    var isSimpleParameterList = true
}

/// The `ScopeNode` of a parse's root.
struct ScopeNode {
    enum Kind {
        case program
        case eval
        case moduleProgram(ModuleProgramData)
        case function(FunctionData)
    }

    /// What a `ModuleProgramNode` adds.
    struct ModuleProgramData {
        var moduleScopeData: ModuleScopeDataHandle
    }

    /// What a `FunctionNode` adds.
    struct FunctionData {
        var identifier: JSC.JSParseIdentifier
        var functionMode: JSC.FunctionMode
        var parameters: ParameterRange
    }

    var header: NodeHeader
    var startStartOffset: UInt32
    var features: JSC.CodeFeatures
    var lexicallyScopedFeatures: JSC.LexicallyScopedFeatures
    var innerArrowFunctionCodeFeatures: JSC.InnerArrowFunctionCodeFeatures
    var source: JSC.JSParseExtent
    var varDeclarations: VariableEnvironmentHandle
    var lexicalVariables: VariableEnvironmentHandle
    var functionStack: FunctionStackRange
    var usedPrivateNameCount: UInt32 = 0
    var statements: SourceElementsID?
    var kind: Kind

    init(
        start: JSC.JSTokenLocation,
        end: JSC.JSTokenLocation,
        source: JSC.JSParseExtent,
        statements: SourceElementsID?,
        varDeclarations: VariableEnvironmentHandle,
        functionStack: FunctionStackRange,
        lexicalVariables: VariableEnvironmentHandle,
        features: JSC.CodeFeatures,
        lexicallyScopedFeatures: JSC.LexicallyScopedFeatures,
        innerArrowFunctionCodeFeatures: JSC.InnerArrowFunctionCodeFeatures,
        kind: Kind
    ) {
        header = NodeHeader(location: end)
        startStartOffset = start.startOffset
        self.features = features
        self.lexicallyScopedFeatures = lexicallyScopedFeatures
        self.innerArrowFunctionCodeFeatures = innerArrowFunctionCodeFeatures
        self.source = source
        self.varDeclarations = varDeclarations
        self.lexicalVariables = lexicalVariables
        self.functionStack = functionStack
        self.statements = statements
        self.kind = kind
    }

    var scopeIsFunction: Bool {
        if case .function = kind { return true }
        return false
    }

    /// `ModuleProgramNode::usesAwait`.
    var usesAwait: Bool { features & JSC.AwaitFeature != 0 }

    var isStrictMode: Bool { lexicallyScopedFeatures & JSC.StrictModeLexicallyScopedFeature != 0 }

    var doAnyInnerArrowFunctionsUseAnyFeature: Bool {
        innerArrowFunctionCodeFeatures != JSC.NoInnerArrowFunctionFeatures
    }
    var doAnyInnerArrowFunctionsUseArguments: Bool {
        innerArrowFunctionCodeFeatures & JSC.ArgumentsInnerArrowFunctionFeature != 0
    }
    var doAnyInnerArrowFunctionsUseSuperCall: Bool {
        innerArrowFunctionCodeFeatures & JSC.SuperCallInnerArrowFunctionFeature != 0
    }
    var doAnyInnerArrowFunctionsUseSuperProperty: Bool {
        innerArrowFunctionCodeFeatures & JSC.SuperPropertyInnerArrowFunctionFeature != 0
    }
    var doAnyInnerArrowFunctionsUseEval: Bool {
        innerArrowFunctionCodeFeatures & JSC.EvalInnerArrowFunctionFeature != 0
    }
    var doAnyInnerArrowFunctionsUseThis: Bool {
        innerArrowFunctionCodeFeatures & JSC.ThisInnerArrowFunctionFeature != 0
    }
    var doAnyInnerArrowFunctionsUseNewTarget: Bool {
        innerArrowFunctionCodeFeatures & JSC.NewTargetInnerArrowFunctionFeature != 0
    }

    var usesEval: Bool { features & JSC.EvalFeature != 0 }
    var hasShadowsArgumentsFeature: Bool { features & JSC.ShadowsArgumentsFeature != 0 }
    var usesArguments: Bool {
        features & JSC.ArgumentsFeature != 0 && features & JSC.ShadowsArgumentsFeature == 0
    }
    var usesArrowFunction: Bool { features & JSC.ArrowFunctionFeature != 0 }
    var usesThis: Bool { features & JSC.ThisFeature != 0 }
    var usesSuperCall: Bool { features & JSC.SuperCallFeature != 0 }
    var usesSuperProperty: Bool { features & JSC.SuperPropertyFeature != 0 }
    var usesNewTarget: Bool { features & JSC.NewTargetFeature != 0 }
    var isAsyncFunctionWithoutAwait: Bool { features & JSC.AsyncFunctionWithoutAwaitFeature != 0 }

    /// `ScopeNode::needsActivation`; whether a variable is captured is the variable environment's, which C++ holds.
    func needsActivation(hasCapturedVariables: Bool) -> Bool {
        hasCapturedVariables || features & (JSC.EvalFeature | JSC.WithFeature) != 0
    }

    var needsNewTargetRegisterForThisScope: Bool { usesSuperCall || usesNewTarget }
}

extension ASTArena {
    // MARK: Parameters

    /// `FunctionParameters::append`.
    mutating func append(
        _ pattern: PatternID,
        defaultValue: ExprID?,
        to parameters: inout FunctionParameters
    ) {
        // http://www.ecma-international.org/ecma-262/6.0/index.html#sec-functiondeclarationinstantiation
        // This implements IsSimpleParameterList in the Ecma 2015 spec.
        // If IsSimpleParameterList is false, we will create a strict-mode like arguments object.
        // IsSimpleParameterList is false if the argument list contains any default parameter values,
        // a rest parameter, or any destructuring patterns.
        // If we do have default parameters, destructuring parameters, or a rest parameter, our parameters will be allocated in a different scope.
        let hasDefaultParameterValue = defaultValue != nil
        let isSimpleParameter = !hasDefaultParameterValue && self[pattern].isBindingNode
        parameters.isSimpleParameterList = parameters.isSimpleParameterList && isSimpleParameter

        let parameter = statementLists.parameters.append(
            ParameterNode(pattern: pattern, defaultValue: defaultValue),
            sourceLength: sourceLength
        )
        if let last = parameters.last {
            statementLists.parameters.modify(last) { $0.next = parameter }
        } else {
            parameters.first = parameter
        }
        parameters.last = parameter
        parameters.count += 1
    }

    /// Lays a function's parameters out in order, for `parameter(at:of:)`.
    ///
    /// The parameters of a function nested in a default value are appended between this function's own, so the cells
    /// themselves are not contiguous.
    mutating func finish(_ parameters: FunctionParameters) -> ParameterRange {
        let start = UInt32(statementLists.parameterTable.count)
        var next = parameters.first
        while let id = next {
            let parameter = statementLists.parameters[id]
            statementLists.parameterTable.append((parameter.pattern, parameter.defaultValue))
            next = parameter.next
        }
        return ParameterRange(
            start: start,
            count: parameters.count,
            isSimpleParameterList: parameters.isSimpleParameterList
        )
    }

    func parameter(at index: Int, of range: ParameterRange) -> (pattern: PatternID, defaultValue: ExprID?) {
        precondition(index >= 0 && index < Int(range.count))
        return statementLists.parameterTable[Int(range.start) + index]
    }

    // MARK: Scopes

    func singleStatement(of scope: ScopeNode) -> StmtID? {
        singleStatement(of: scope.statements)
    }

    func hasCompletionValue(_ scope: ScopeNode) -> Bool {
        hasCompletionValue(scope.statements)
    }

    func hasEarlyBreakOrContinue(_ scope: ScopeNode) -> Bool {
        hasEarlyBreakOrContinue(scope.statements)
    }

    func isEmptyBody(_ scope: ScopeNode) -> Bool {
        scope.statements == nil
    }

    /// `ScopeNode::analyzeModule`.
    func analyzeModule(_ scope: ScopeNode, _ analyze: (StmtID, StatementNode) -> Bool) -> Bool {
        analyzeModule(scope.statements, analyze)
    }
}
