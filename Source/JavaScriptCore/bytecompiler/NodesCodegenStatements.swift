//  Copyright (C) 1999-2002 Harri Porten (porten@kde.org)
//  Copyright (C) 2001 Peter Kelly (pmk@post.com)
//  Copyright (C) 2003-2022 Apple Inc. All rights reserved.
//  Copyright (C) 2007 Cameron Zwarich (cwzwarich@uwaterloo.ca)
//  Copyright (C) 2007 Maks Orlovich
//  Copyright (C) 2007 Eric Seidel <eric@webkit.org>
// Copyright (C) 2012 Igalia, S.L.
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
// Copyright (C) 2026 Apple Inc. All rights reserved.

internal import JSCSwiftBoundary

// The bytecode of statements, loops, try and finally, the roots of a parse, function bodies, classes and module
// declarations. The expression dispatch reaches the function, class, yield, await and empty declaration entries here.

extension BytecodeGenerator {
    // MARK: Small helpers

    fileprivate func isBlock(_ statement: StmtID) -> Bool {
        if case .block = arena.value[statement].kind { true } else { false }
    }

    /// Where the control flow profiler places the end of a statement: past the closing brace of a block.
    fileprivate func profilerEndOffset(_ statement: StmtID) -> Int32 {
        arena.value[statement].header.endOffset + (isBlock(statement) ? 1 : 0)
    }

    fileprivate mutating func labelName(
        _ identifier: JSC.JSParseIdentifier,
        in context: inout GeneratorContext
    ) -> IdentifierKey? {
        // An unlabeled break or continue carries the parse's null identifier, a well-known handle that is not the
        // null handle: test the identifier itself.
        guard !identifier.isNull else { return nil }
        let name = self.identifier(identifier, in: &context)
        return name.isNull() ? nil : key(of: name, in: &context)
    }

    fileprivate func breakLabel(_ scope: LabelScope) -> Label {
        scratch.value.labelScopes[scope].breakTarget
    }

    fileprivate func continueLabel(_ scope: LabelScope) -> Label {
        guard let target = scratch.value.labelScopes[scope].continueTarget else {
            preconditionFailure("a loop scope has a continue target")
        }
        return target
    }

    fileprivate func environmentNode(
        _ lexicalVariables: VariableEnvironmentHandle,
        _ functionStack: FunctionStackRange = FunctionStackRange()
    ) -> VariableEnvironmentNode {
        VariableEnvironmentNode(
            lexicalVariables: lexicalVariables,
            functionStack: functionStack
        )
    }

    fileprivate mutating func emitBodyWithUsingIfNeeded(
        _ environment: VariableEnvironmentHandle,
        in context: inout GeneratorContext,
        _ body: Body
    ) {
        emitBodyWithUsingIfNeeded(
            usingCount: context.environmentUsingDeclarationCount(environment.index),
            hasAwaitUsing: context.environmentHasAwaitUsingDeclaration(environment.index),
            emitBody: body,
            in: &context
        )
    }

    /// `position + length`: a source offset plus the length of a name in that source cannot overflow.
    fileprivate func advanced(_ position: JSC.JSTextPosition, by length: UInt32) -> JSC.JSTextPosition {
        var result = position
        result.offset = result.offset &+ Int32(truncatingIfNeeded: length)
        return result
    }

    // MARK: Statement dispatch

    mutating func emitBytecode(_ node: StmtID, _ dst: RegisterID?, in context: inout GeneratorContext) {
        switch arena.value[node].kind {
        case .empty:
            break
        case .debugger:
            emitDebuggerStatementCase(node, in: &context)
        case .expression:
            emitExpressionStatementCase(node, dst, in: &context)
        case .declaration:
            emitDeclarationStatementCase(node, dst, in: &context)
        case .block:
            emitBlockStatementCase(node, dst, in: &context)
        case .ifElse:
            emitIfElseStatementCase(node, dst, in: &context)
        case .doWhile:
            emitDoWhileStatementCase(node, dst, in: &context)
        case .while:
            emitWhileStatementCase(node, dst, in: &context)
        case .for:
            emitForStatementCase(node, dst, in: &context)
        case .forIn:
            emitForInStatementCase(node, dst, in: &context)
        case .forOf:
            emitForOfStatementCase(node, dst, in: &context)
        case .continue:
            emitContinueStatementCase(node, dst, in: &context)
        case .break:
            emitBreakStatementCase(node, dst, in: &context)
        case .return:
            emitReturnStatementCase(node, dst, in: &context)
        case .with:
            emitWithStatementCase(node, dst, in: &context)
        case .label:
            emitLabelStatementCase(node, dst, in: &context)
        case .throw:
            emitThrowStatementCase(node, dst, in: &context)
        case .try:
            emitTryStatementCase(node, dst, in: &context)
        case .switch:
            emitSwitchStatementCase(node, dst, in: &context)
        case .functionDeclaration:
            emitFunctionDeclarationStatementCase(node, dst, in: &context)
        case .classDeclaration:
            emitClassDeclarationStatementCase(node, dst, in: &context)
        case .defineField:
            emitDefineFieldStatementCase(node, dst, in: &context)
        case .importDeclaration, .exportAllDeclaration, .exportNamedDeclaration:
            // Do nothing at runtime.
            break
        case .exportDefaultDeclaration:
            emitExportDefaultDeclarationStatementCase(node, dst, in: &context)
        case .exportLocalDeclaration:
            emitExportLocalDeclarationStatementCase(node, dst, in: &context)
        }
    }

    // The statements whose node holds a payload or whose code reads the header read them here, so the dispatcher
    // reads only the kind and branches: matched with its bindings in one switch, every case's payload is loaded
    // before the branch, in a frame the inlined bodies need.
    @inline(never)
    private mutating func emitDebuggerStatementCase(_ node: StmtID, in context: inout GeneratorContext) {
        emitDebugHook(JSC.DidReachDebuggerStatement, arena.value[node].header.position, in: &context)
    }

    @inline(never)
    private mutating func emitExpressionStatementCase(
        _ node: StmtID,
        _ dst: RegisterID?,
        in context: inout GeneratorContext
    ) {
        guard case .expression(let expression) = arena.value[node].kind else {
            preconditionFailure("the dispatcher matched another kind")
        }
        _ = emitNodeInTailPositionFromExprStatementNode(dst, expression, in: &context)
    }

    @inline(never)
    private mutating func emitDeclarationStatementCase(
        _ node: StmtID,
        _ dst: RegisterID?,
        in context: inout GeneratorContext
    ) {
        guard case .declaration(let expression) = arena.value[node].kind else {
            preconditionFailure("the dispatcher matched another kind")
        }
        emitNode(expression, in: &context)
    }

    @inline(never)
    private mutating func emitBlockStatementCase(
        _ node: StmtID,
        _ dst: RegisterID?,
        in context: inout GeneratorContext
    ) {
        guard case .block(let block) = arena.value[node].kind else {
            preconditionFailure("the dispatcher matched another kind")
        }
        emitBlockBytecode(block, dst, in: &context)
    }

    @inline(never)
    private mutating func emitIfElseStatementCase(
        _ node: StmtID,
        _ dst: RegisterID?,
        in context: inout GeneratorContext
    ) {
        guard case .ifElse(let ifElse) = arena.value[node].kind else {
            preconditionFailure("the dispatcher matched another kind")
        }
        emitIfElseBytecode(ifElse, dst, in: &context)
    }

    @inline(never)
    private mutating func emitDoWhileStatementCase(
        _ node: StmtID,
        _ dst: RegisterID?,
        in context: inout GeneratorContext
    ) {
        guard case .doWhile(let doWhile) = arena.value[node].kind else {
            preconditionFailure("the dispatcher matched another kind")
        }
        emitDoWhileBytecode(doWhile, dst, in: &context)
    }

    @inline(never)
    private mutating func emitWhileStatementCase(
        _ node: StmtID,
        _ dst: RegisterID?,
        in context: inout GeneratorContext
    ) {
        guard case .while(let whileStatement) = arena.value[node].kind else {
            preconditionFailure("the dispatcher matched another kind")
        }
        emitWhileBytecode(whileStatement, dst, in: &context)
    }

    @inline(never)
    private mutating func emitForStatementCase(
        _ node: StmtID,
        _ dst: RegisterID?,
        in context: inout GeneratorContext
    ) {
        guard case .for(let forStatement) = arena.value[node].kind else {
            preconditionFailure("the dispatcher matched another kind")
        }
        emitForBytecode(forStatement, dst, in: &context)
    }

    @inline(never)
    private mutating func emitForInStatementCase(
        _ node: StmtID,
        _ dst: RegisterID?,
        in context: inout GeneratorContext
    ) {
        guard case .forIn(let enumeration) = arena.value[node].kind else {
            preconditionFailure("the dispatcher matched another kind")
        }
        emitForInBytecode(enumeration, dst, in: &context)
    }

    @inline(never)
    private mutating func emitForOfStatementCase(
        _ node: StmtID,
        _ dst: RegisterID?,
        in context: inout GeneratorContext
    ) {
        guard case .forOf(let enumeration, _) = arena.value[node].kind else {
            preconditionFailure("the dispatcher matched another kind")
        }
        emitForOfBytecode(node, enumeration, dst, in: &context)
    }

    @inline(never)
    private mutating func emitContinueStatementCase(
        _ node: StmtID,
        _ dst: RegisterID?,
        in context: inout GeneratorContext
    ) {
        let statement = arena.value[node]
        guard case .continue(let jump) = statement.kind else {
            preconditionFailure("the dispatcher matched another kind")
        }
        emitContinueBytecode(jump, endOffset: statement.header.endOffset, in: &context)
    }

    @inline(never)
    private mutating func emitBreakStatementCase(
        _ node: StmtID,
        _ dst: RegisterID?,
        in context: inout GeneratorContext
    ) {
        let statement = arena.value[node]
        guard case .break(let jump) = statement.kind else {
            preconditionFailure("the dispatcher matched another kind")
        }
        emitBreakBytecode(jump, endOffset: statement.header.endOffset, in: &context)
    }

    @inline(never)
    private mutating func emitReturnStatementCase(
        _ node: StmtID,
        _ dst: RegisterID?,
        in context: inout GeneratorContext
    ) {
        let statement = arena.value[node]
        guard case .return(let returnStatement) = statement.kind else {
            preconditionFailure("the dispatcher matched another kind")
        }
        emitReturnBytecode(returnStatement, statement.header, dst, in: &context)
    }

    @inline(never)
    private mutating func emitWithStatementCase(
        _ node: StmtID,
        _ dst: RegisterID?,
        in context: inout GeneratorContext
    ) {
        guard case .with(let with) = arena.value[node].kind else {
            preconditionFailure("the dispatcher matched another kind")
        }
        emitWithBytecode(with, dst, in: &context)
    }

    @inline(never)
    private mutating func emitLabelStatementCase(
        _ node: StmtID,
        _ dst: RegisterID?,
        in context: inout GeneratorContext
    ) {
        guard case .label(let label) = arena.value[node].kind else {
            preconditionFailure("the dispatcher matched another kind")
        }
        emitLabelBytecode(label, dst, in: &context)
    }

    @inline(never)
    private mutating func emitThrowStatementCase(
        _ node: StmtID,
        _ dst: RegisterID?,
        in context: inout GeneratorContext
    ) {
        let statement = arena.value[node]
        guard case .throw(let throwStatement) = statement.kind else {
            preconditionFailure("the dispatcher matched another kind")
        }
        emitThrowBytecode(throwStatement, endOffset: statement.header.endOffset, in: &context)
    }

    @inline(never)
    private mutating func emitTryStatementCase(
        _ node: StmtID,
        _ dst: RegisterID?,
        in context: inout GeneratorContext
    ) {
        guard case .try(let tryStatement) = arena.value[node].kind else {
            preconditionFailure("the dispatcher matched another kind")
        }
        emitTryBytecode(tryStatement, dst, in: &context)
    }

    @inline(never)
    private mutating func emitSwitchStatementCase(
        _ node: StmtID,
        _ dst: RegisterID?,
        in context: inout GeneratorContext
    ) {
        let statement = arena.value[node]
        guard case .switch(let switchStatement) = statement.kind else {
            preconditionFailure("the dispatcher matched another kind")
        }
        emitSwitchBytecode(switchStatement, dst, endOffset: statement.header.endOffset, in: &context)
    }

    @inline(never)
    private mutating func emitFunctionDeclarationStatementCase(
        _ node: StmtID,
        _ dst: RegisterID?,
        in context: inout GeneratorContext
    ) {
        guard case .functionDeclaration(let metadata) = arena.value[node].kind else {
            preconditionFailure("the dispatcher matched another kind")
        }
        hoistSloppyModeFunctionIfNecessary(metadata, in: &context)
    }

    @inline(never)
    private mutating func emitClassDeclarationStatementCase(
        _ node: StmtID,
        _ dst: RegisterID?,
        in context: inout GeneratorContext
    ) {
        guard case .classDeclaration(let classExpression) = arena.value[node].kind else {
            preconditionFailure("the dispatcher matched another kind")
        }
        emitNode(classExpression, in: &context)
    }

    @inline(never)
    private mutating func emitDefineFieldStatementCase(
        _ node: StmtID,
        _ dst: RegisterID?,
        in context: inout GeneratorContext
    ) {
        let statement = arena.value[node]
        guard case .defineField(let field) = statement.kind else {
            preconditionFailure("the dispatcher matched another kind")
        }
        emitDefineFieldBytecode(field, statement.header.position, in: &context)
    }

    @inline(never)
    private mutating func emitExportDefaultDeclarationStatementCase(
        _ node: StmtID,
        _ dst: RegisterID?,
        in context: inout GeneratorContext
    ) {
        guard case .exportDefaultDeclaration(let export) = arena.value[node].kind else {
            preconditionFailure("the dispatcher matched another kind")
        }
        emitNode(dst, export.declaration, in: &context)
    }

    @inline(never)
    private mutating func emitExportLocalDeclarationStatementCase(
        _ node: StmtID,
        _ dst: RegisterID?,
        in context: inout GeneratorContext
    ) {
        guard case .exportLocalDeclaration(let declaration) = arena.value[node].kind else {
            preconditionFailure("the dispatcher matched another kind")
        }
        emitNode(dst, declaration, in: &context)
    }

    // MARK: SourceElements and blocks

    fileprivate mutating func emitSourceElementsBytecode(
        _ elements: SourceElementsID?,
        _ dst: RegisterID?,
        in context: inout GeneratorContext
    ) {
        guard let elements else { return }
        let head = arena.value[elements].head
        let lastStatementWithCompletionValue =
            shouldBeConcernedWithCompletionValue ? arena.value.lastStatementWithCompletionValue(elements) : nil

        var statement = head
        while let id = statement {
            if shouldBeConcernedWithCompletionValue {
                if id == lastStatementWithCompletionValue {
                    emitLoadUndefined(dst, in: &context)
                }
                emitNodeInTailPosition(dst, id, in: &context)
            } else {
                emitNodeInTailPosition(ignoredResult, id, in: &context)
            }
            statement = arena.value[id].next
        }
    }

    fileprivate mutating func emitBlockBytecode(
        _ block: BlockStatement,
        _ dst: RegisterID?,
        in context: inout GeneratorContext
    ) {
        guard let statements = block.statements else { return }
        let scope = environmentNode(block.lexicalVariables, block.functionStack)
        _ = pushLexicalScope(scope, .letConstScope, .optimize, .isNested, in: &context)

        emitBodyWithUsingIfNeeded(block.lexicalVariables, in: &context) { generator, context in
            generator.emitSourceElementsBytecode(statements, dst, in: &context)
        }

        popLexicalScope(scope, in: &context)
    }

    // MARK: Empty declarations

    mutating func emitEmptyVarExpressionBytecode(
        _ node: ExprID,
        _ name: JSC.JSParseIdentifier,
        in context: inout GeneratorContext
    ) -> RegisterID? {
        // It's safe to return null here because this node will always be a child node of DeclarationStatement which ignores our return value.
        guard shouldEmitTypeProfilerHooks else { return nil }

        let ident = identifier(name, in: &context)
        let position = arena.value[node].position
        let variable = variable(ident, in: &context)
        if let local = variable.local {
            emitProfileType(
                local,
                variable,
                startDivot: position,
                endDivot: advanced(position, by: UInt32(ident.length())),
                in: &context
            )
        } else {
            let scope = emitResolveScope(nil, variable, in: &context)
            if let scope { scratch.value.registers.retainUse(scope) }
            defer { if let scope { scratch.value.registers.releaseUse(scope) } }
            let value = emitGetFromScope(
                newTemporary(in: &context),
                scope: scope,
                variable,
                JSC.DoNotThrowIfNotFound,
                in: &context
            )
            scratch.value.registers.retainUse(value)
            defer { scratch.value.registers.releaseUse(value) }
            emitProfileType(
                value,
                variable,
                startDivot: position,
                endDivot: advanced(position, by: UInt32(ident.length())),
                in: &context
            )
        }

        return nil
    }

    mutating func emitEmptyLetExpressionBytecode(
        _ node: ExprID,
        _ name: JSC.JSParseIdentifier,
        in context: inout GeneratorContext
    ) -> RegisterID? {
        // Lexical declarations like 'let' must move undefined into their variables so we don't
        // get TDZ errors for situations like this: `let x; x;`
        let ident = identifier(name, in: &context)
        let position = arena.value[node].position
        let variable = variable(ident, in: &context)
        if let local = variable.local {
            emitLoadUndefined(local, in: &context)
            emitProfileType(
                local,
                variable,
                startDivot: position,
                endDivot: advanced(position, by: UInt32(ident.length())),
                in: &context
            )
        } else {
            let scope = emitResolveScope(nil, variable, in: &context)
            if let scope { scratch.value.registers.retainUse(scope) }
            defer { if let scope { scratch.value.registers.releaseUse(scope) } }
            let value = unwrap(emitLoadUndefined(nil, in: &context))
            scratch.value.registers.retainUse(value)
            defer { scratch.value.registers.releaseUse(value) }
            emitPutToScope(
                scope,
                variable,
                value: value,
                ecmaMode.isStrict() ? JSC.ThrowIfNotFound : JSC.DoNotThrowIfNotFound,
                .Initialization,
                in: &context
            )
            emitProfileType(
                value,
                variable,
                startDivot: position,
                endDivot: advanced(position, by: UInt32(ident.length())),
                in: &context
            )
        }

        liftTDZCheckIfPossible(variable, in: &context)

        // It's safe to return null here because this node will always be a child node of DeclarationStatement which ignores our return value.
        return nil
    }

    // MARK: If

    fileprivate func singleStatement(_ statement: StmtID) -> StmtID? {
        if case .block(let block) = arena.value[statement].kind {
            return arena.value.singleStatement(of: block)
        }
        return statement
    }

    fileprivate mutating func trivialTarget(
        _ jump: JumpStatement,
        isBreak: Bool,
        in context: inout GeneratorContext
    ) -> Label? {
        if shouldEmitDebugHooks {
            return nil
        }

        let name = labelName(jump.identifier, in: &context)
        guard let scope = isBreak ? breakTarget(name) : continueTarget(name) else {
            preconditionFailure("a break or continue has a target")
        }

        if labelScopeDepth != Int(scratch.value.labelScopes[scope].scopeDepth) {
            return nil
        }

        return isBreak ? breakLabel(scope) : continueLabel(scope)
    }

    fileprivate mutating func tryFoldBreakAndContinue(
        _ ifBlock: StmtID,
        trueTarget: inout Label,
        fallThroughMode: inout JSC.FallThroughMode,
        in context: inout GeneratorContext
    ) -> Bool {
        guard let singleStatement = singleStatement(ifBlock) else {
            return false
        }

        let jump: JumpStatement
        let isBreak: Bool
        switch arena.value[singleStatement].kind {
        case .break(let breakStatement):
            (jump, isBreak) = (breakStatement, true)
        case .continue(let continueStatement):
            (jump, isBreak) = (continueStatement, false)
        default:
            return false
        }

        guard let target = trivialTarget(jump, isBreak: isBreak, in: &context) else {
            return false
        }
        trueTarget = target
        fallThroughMode = JSC.FallThroughMeansFalse
        return true
    }

    fileprivate mutating func emitIfElseBytecode(
        _ node: IfElseStatement,
        _ dst: RegisterID?,
        in context: inout GeneratorContext
    ) {
        if shouldBeConcernedWithCompletionValue {
            if arena.value.hasEarlyBreakOrContinue(node.ifBlock)
                || node.elseBlock.map({ arena.value.hasEarlyBreakOrContinue($0) }) == true
            {
                emitLoadUndefined(dst, in: &context)
            }
        }

        let beforeThen = newLabel()
        defer { sink.labels.releaseUse(beforeThen) }
        let beforeElse = newLabel()
        defer { sink.labels.releaseUse(beforeElse) }
        let afterElse = newLabel()
        defer { sink.labels.releaseUse(afterElse) }

        var trueTarget = beforeThen
        let falseTarget = beforeElse
        var fallThroughMode = JSC.FallThroughMeansTrue
        let didFoldIfBlock = tryFoldBreakAndContinue(
            node.ifBlock,
            trueTarget: &trueTarget,
            fallThroughMode: &fallThroughMode,
            in: &context
        )

        emitNodeInConditionContext(
            node.condition,
            trueTarget: trueTarget,
            falseTarget: falseTarget,
            fallThroughMode: fallThroughMode,
            in: &context
        )
        emitLabel(beforeThen, in: &context)
        emitProfileControlFlow(arena.value[node.ifBlock].header.startOffset, in: &context)

        if !didFoldIfBlock {
            emitNodeInTailPosition(dst, node.ifBlock, in: &context)
            if node.elseBlock != nil {
                emitJump(afterElse, in: &context)
            }
        }

        emitLabel(beforeElse, in: &context)

        if let elseBlock = node.elseBlock {
            emitProfileControlFlow(profilerEndOffset(node.ifBlock), in: &context)
            emitNodeInTailPosition(dst, elseBlock, in: &context)
        }

        emitLabel(afterElse, in: &context)
        emitProfileControlFlow(profilerEndOffset(node.elseBlock ?? node.ifBlock), in: &context)
    }

    // MARK: Loops

    fileprivate mutating func emitDoWhileBytecode(
        _ node: DoWhileStatement,
        _ dst: RegisterID?,
        in context: inout GeneratorContext
    ) {
        if shouldBeConcernedWithCompletionValue && arena.value.hasEarlyBreakOrContinue(node.statement) {
            emitLoadUndefined(dst, in: &context)
        }

        let scope = newLabelScope(.loop)
        defer { scratch.value.labelScopes.releaseUse(scope) }

        let topOfLoop = newLabel()
        defer { sink.labels.releaseUse(topOfLoop) }
        emitLabel(topOfLoop, in: &context)
        emitLoopHint(in: &context)

        emitNodeInTailPosition(dst, node.statement, in: &context)

        emitLabel(continueLabel(scope), in: &context)
        emitNodeInConditionContext(
            node.condition,
            trueTarget: topOfLoop,
            falseTarget: breakLabel(scope),
            fallThroughMode: JSC.FallThroughMeansFalse,
            in: &context
        )

        emitLabel(breakLabel(scope), in: &context)
    }

    fileprivate mutating func emitWhileBytecode(
        _ node: WhileStatement,
        _ dst: RegisterID?,
        in context: inout GeneratorContext
    ) {
        if shouldBeConcernedWithCompletionValue && arena.value.hasEarlyBreakOrContinue(node.statement) {
            emitLoadUndefined(dst, in: &context)
        }

        let scope = newLabelScope(.loop)
        defer { scratch.value.labelScopes.releaseUse(scope) }
        let topOfLoop = newLabel()
        defer { sink.labels.releaseUse(topOfLoop) }

        emitNodeInConditionContext(
            node.condition,
            trueTarget: topOfLoop,
            falseTarget: breakLabel(scope),
            fallThroughMode: JSC.FallThroughMeansTrue,
            in: &context
        )

        emitLabel(topOfLoop, in: &context)
        emitLoopHint(in: &context)

        emitProfileControlFlow(arena.value[node.statement].header.startOffset, in: &context)
        emitNodeInTailPosition(dst, node.statement, in: &context)

        emitLabel(continueLabel(scope), in: &context)

        emitNodeInConditionContext(
            node.condition,
            trueTarget: topOfLoop,
            falseTarget: breakLabel(scope),
            fallThroughMode: JSC.FallThroughMeansFalse,
            in: &context
        )

        emitLabel(breakLabel(scope), in: &context)

        emitProfileControlFlow(profilerEndOffset(node.statement), in: &context)
    }

    fileprivate mutating func emitForBytecode(
        _ node: ForStatement,
        _ dst: RegisterID?,
        in context: inout GeneratorContext
    ) {
        if shouldBeConcernedWithCompletionValue && arena.value.hasEarlyBreakOrContinue(node.statement) {
            emitLoadUndefined(dst, in: &context)
        }

        let scopeNode = environmentNode(node.lexicalVariables)
        let forLoopSymbolTable = pushLexicalScope(scopeNode, .letConstScope, .optimize, .isNested, in: &context)

        emitBodyWithUsingIfNeeded(node.lexicalVariables, in: &context) { generator, context in
            generator.emitForLoop(node, scopeNode, forLoopSymbolTable, dst, in: &context)
        }

        popLexicalScope(scopeNode, in: &context)
        emitProfileControlFlow(profilerEndOffset(node.statement), in: &context)
    }

    private mutating func emitForLoop(
        _ node: ForStatement,
        _ scopeNode: VariableEnvironmentNode,
        _ forLoopSymbolTable: RegisterID?,
        _ dst: RegisterID?,
        in context: inout GeneratorContext
    ) {
        let scope = newLabelScope(.loop)
        defer { scratch.value.labelScopes.releaseUse(scope) }

        if let initializer = node.initializer {
            emitNodeInIgnoreResultPosition(initializer, in: &context)
            if node.initializerContainsClosure {
                prepareLexicalScopeForNextForLoopIteration(scopeNode, forLoopSymbolTable, in: &context)
            }
        }

        let topOfLoop = newLabel()
        defer { sink.labels.releaseUse(topOfLoop) }
        if let condition = node.condition {
            emitNodeInConditionContext(
                condition,
                trueTarget: topOfLoop,
                falseTarget: breakLabel(scope),
                fallThroughMode: JSC.FallThroughMeansTrue,
                in: &context
            )
        }

        emitLabel(topOfLoop, in: &context)
        emitLoopHint(in: &context)
        emitProfileControlFlow(arena.value[node.statement].header.startOffset, in: &context)

        emitNodeInTailPosition(dst, node.statement, in: &context)

        emitLabel(continueLabel(scope), in: &context)
        prepareLexicalScopeForNextForLoopIteration(scopeNode, forLoopSymbolTable, in: &context)
        if let increment = node.increment {
            emitNodeInIgnoreResultPosition(increment, in: &context)
        }

        if let condition = node.condition {
            emitNodeInConditionContext(
                condition,
                trueTarget: topOfLoop,
                falseTarget: breakLabel(scope),
                fallThroughMode: JSC.FallThroughMeansFalse,
                in: &context
            )
        } else {
            emitJump(topOfLoop, in: &context)
        }

        emitLabel(breakLabel(scope), in: &context)
    }

    // MARK: For-in

    private mutating func tryGetBoundLocal(_ lexpr: ExprID, in context: inout GeneratorContext) -> RegisterID? {
        switch arena.value[lexpr].kind {
        case .resolve(let resolve):
            return variable(identifier(resolve.identifier, in: &context), in: &context).local
        case .destructuringAssignment(let assignment):
            guard case .binding(let binding) = arena.value[assignment.bindings].kind else {
                return nil
            }
            let variable = variable(identifier(binding.boundProperty, in: &context), in: &context)
            if variable.isSpecial {
                return nil
            }
            return variable.local
        default:
            return nil
        }
    }

    private mutating func emitForInLoopHeader(
        _ node: EnumerationStatement,
        propertyName: RegisterID,
        in context: inout GeneratorContext
    ) {
        let lexprPosition = arena.value[node.lexpr].position
        func emitResolveVariable(
            _ generator: inout BytecodeGenerator,
            _ name: JSC.JSParseIdentifier,
            in context: inout GeneratorContext
        ) {
            let ident = generator.identifier(name, in: &context)
            let variable = generator.variable(ident, in: &context)
            if let local = variable.local {
                if variable.isReadOnly {
                    _ = generator.emitReadOnlyExceptionIfNeeded(variable, in: &context)
                }
                _ = generator.move(local, propertyName, in: &context)
            } else {
                let data = node.exceptionData
                if generator.ecmaMode.isStrict() {
                    generator.emitExpressionInfo(
                        divot: data.divot,
                        divotStart: data.divotStart,
                        divotEnd: data.divotEnd,
                        in: &context
                    )
                }
                if variable.isReadOnly {
                    _ = generator.emitReadOnlyExceptionIfNeeded(variable, in: &context)
                }
                let scope = generator.emitResolveScope(nil, variable, in: &context)
                if let scope { generator.scratch.value.registers.retainUse(scope) }
                defer { if let scope { generator.scratch.value.registers.releaseUse(scope) } }
                generator.emitExpressionInfo(
                    divot: data.divot,
                    divotStart: data.divotStart,
                    divotEnd: data.divotEnd,
                    in: &context
                )
                generator.emitPutToScope(
                    scope,
                    variable,
                    value: propertyName,
                    generator.ecmaMode.isStrict() ? JSC.ThrowIfNotFound : JSC.DoNotThrowIfNotFound,
                    .NotInitialization,
                    in: &context
                )
            }
            generator.emitProfileType(
                propertyName,
                variable,
                startDivot: lexprPosition,
                endDivot: generator.advanced(lexprPosition, by: UInt32(ident.length())),
                in: &context
            )
        }

        switch arena.value[node.lexpr].kind {
        case .resolve(let resolve):
            emitResolveVariable(&self, resolve.identifier, in: &context)

        case .assignResolve(let assign):
            emitResolveVariable(&self, assign.identifier, in: &context)

        case .dotAccessor(let assignNode):
            let base = unwrap(emitNode(assignNode.base, in: &context))
            scratch.value.registers.retainUse(base)
            defer { scratch.value.registers.releaseUse(base) }
            let data = assignNode.exceptionData
            emitExpressionInfo(divot: data.divot, divotStart: data.divotStart, divotEnd: data.divotEnd, in: &context)
            emitPutProperty(assignNode, at: arena.value[node.lexpr].position, base: base, value: propertyName, in: &context)
            emitProfileType(propertyName, startDivot: data.divotStart, endDivot: data.divotEnd, in: &context)

        case .bracketAccessor(let assignNode):
            let base = unwrap(emitNode(assignNode.base, in: &context))
            scratch.value.registers.retainUse(base)
            defer { scratch.value.registers.releaseUse(base) }
            let subscriptRegister = unwrap(emitNodeForProperty(assignNode.subscript, in: &context))
            scratch.value.registers.retainUse(subscriptRegister)
            defer { scratch.value.registers.releaseUse(subscriptRegister) }
            let data = assignNode.exceptionData
            emitExpressionInfo(divot: data.divot, divotStart: data.divotStart, divotEnd: data.divotEnd, in: &context)
            if assignNode.base.kind(in: arena.value.expressions).isSuperNode {
                let thisValue = ensureThis(in: &context)
                scratch.value.registers.retainUse(thisValue)
                defer { scratch.value.registers.releaseUse(thisValue) }
                emitPutByVal(base, thisValue: thisValue, property: subscriptRegister, value: propertyName, in: &context)
            } else {
                emitPutByVal(base, property: subscriptRegister, value: propertyName, in: &context)
            }
            emitProfileType(propertyName, startDivot: data.divotStart, endDivot: data.divotEnd, in: &context)

        case .destructuringAssignment(let assignNode):
            guard case .binding(let simpleBinding) = arena.value[assignNode.bindings].kind else {
                bindValue(assignNode.bindings, propertyName, in: &context)
                return
            }

            let variable = variable(identifier(simpleBinding.boundProperty, in: &context), in: &context)
            guard let local = variable.local, !variable.isSpecial else {
                bindValue(assignNode.bindings, propertyName, in: &context)
                return
            }
            _ = move(local, propertyName, in: &context)
            emitProfileType(
                propertyName,
                variable,
                startDivot: simpleBinding.divotStart,
                endDivot: simpleBinding.divotEnd,
                in: &context
            )

        default:
            preconditionFailure("the left side of a for-in is a reference")
        }
    }

    fileprivate mutating func emitForInBytecode(
        _ node: EnumerationStatement,
        _ dst: RegisterID?,
        in context: inout GeneratorContext
    ) {
        let lexpr = arena.value[node.lexpr]
        if !lexpr.isAssignResolveNode && !lexpr.isAssignmentLocation {
            assert(lexpr.isFunctionCall)
            emitNode(node.lexpr, in: &context)
            emitThrowReferenceError(node.exceptionData, .forInNotReference, in: &context)
            return
        }

        if shouldBeConcernedWithCompletionValue && arena.value.hasEarlyBreakOrContinue(node.statement) {
            emitLoadUndefined(dst, in: &context)
        }

        let scopeNode = environmentNode(node.lexicalVariables)
        let forLoopSymbolTable = pushLexicalScope(scopeNode, .letConstScope, .optimize, .isNested, in: &context)

        if lexpr.isAssignResolveNode {
            emitNodeInIgnoreResultPosition(node.lexpr, in: &context)
        }

        let base = newRetainedTemporary(in: &context)
        defer { scratch.value.registers.releaseUse(base) }

        emitNode(base, node.expr, in: &context)
        let local = tryGetBoundLocal(node.lexpr, in: &context)
        if let local { scratch.value.registers.retainUse(local) }
        defer { if let local { scratch.value.registers.releaseUse(local) } }

        let baseVariable = tryResolveVariable(node.expr, in: &context)

        let profilerStartOffset = arena.value[node.statement].header.startOffset
        let profilerEndOffset = profilerEndOffset(node.statement)

        do {
            var enumerator = newRetainedTemporary(in: &context)
            defer { scratch.value.registers.releaseUse(enumerator) }
            let mode = unwrap(
                emitLoad(
                    newTemporary(in: &context),
                    JSC.BytecodeGeneratorContext.encodedNumber(JSC.BytecodeGeneratorContext.propertyNameEnumeratorInitMode()),
                    in: &context
                )
            )
            scratch.value.registers.retainUse(mode)
            defer { scratch.value.registers.releaseUse(mode) }
            let index = unwrap(
                emitLoad(newTemporary(in: &context), JSC.BytecodeGeneratorContext.encodedNumber(Int32(0)), in: &context)
            )
            scratch.value.registers.retainUse(index)
            defer { scratch.value.registers.releaseUse(index) }
            let propertyName = newRetainedTemporary(in: &context)
            defer { scratch.value.registers.releaseUse(propertyName) }
            let scope = newLabelScope(.loop)
            defer { scratch.value.labelScopes.releaseUse(scope) }

            let newEnumerator = emitGetPropertyEnumerator(newTemporary(in: &context), base: base, in: &context)
            scratch.value.registers.retainUse(newEnumerator)
            scratch.value.registers.releaseUse(enumerator)
            enumerator = newEnumerator
            emitJumpIfEmptyPropertyNameEnumerator(enumerator, breakLabel(scope), in: &context)

            emitLabel(continueLabel(scope), in: &context)
            emitLoopHint(in: &context)
            prepareLexicalScopeForNextForLoopIteration(scopeNode, forLoopSymbolTable, in: &context)
            emitDebugHook(node.lexpr, in: &context) // Pause at the assignment expression for each for..in iteration.

            // FIXME: We should have a way to see if anyone is actually using the propertyName for something other than a get_by_val. If not, we could eliminate the toString in this opcode.
            emitEnumeratorNext(propertyName: propertyName, mode: mode, index: index, base: base, enumerator: enumerator, in: &context)
            emitJumpIfSentinelString(propertyName, breakLabel(scope), in: &context)

            emitForInLoopHeader(node, propertyName: propertyName, in: &context)

            emitProfileControlFlow(profilerStartOffset, in: &context)

            if let local {
                pushForInScope(
                    local: local,
                    propertyName: propertyName,
                    propertyOffset: index,
                    enumerator: enumerator,
                    mode: mode,
                    base: baseVariable,
                    in: &context
                )
            }
            emitNode(dst, node.statement, in: &context)
            if let local {
                popForInScope(local: local, in: &context)
            }

            emitProfileControlFlow(profilerEndOffset, in: &context)
            emitJump(continueLabel(scope), in: &context)

            emitLabel(breakLabel(scope), in: &context)
        }

        popLexicalScope(scopeNode, in: &context)
        emitProfileControlFlow(profilerEndOffset, in: &context)
    }

    // MARK: For-of

    fileprivate mutating func emitForOfBytecode(
        _ forOfNode: StmtID,
        _ node: EnumerationStatement,
        _ dst: RegisterID?,
        in context: inout GeneratorContext
    ) {
        if !node.lexpr.kind(in: arena.value.expressions).isAssignmentLocation {
            assert(arena.value[node.lexpr].isFunctionCall)
            emitNode(node.lexpr, in: &context)
            emitThrowReferenceError(node.exceptionData, .forOfNotReference, in: &context)
            return
        }

        if shouldBeConcernedWithCompletionValue && arena.value.hasEarlyBreakOrContinue(node.statement) {
            emitLoadUndefined(dst, in: &context)
        }

        let scopeNode = environmentNode(node.lexicalVariables)
        let forLoopSymbolTable = pushLexicalScope(scopeNode, .letConstScope, .optimize, .isNested, in: &context)
        let isUsingDeclaration = context.environmentHasUsingDeclaration(node.lexicalVariables.index)
        let isAwaitUsingDeclaration = context.environmentHasAwaitUsingDeclaration(node.lexicalVariables.index)
        emitEnumeration(
            node.exceptionData,
            subject: node.expr,
            forOf: forOfNode,
            forLoopSymbolTable: forLoopSymbolTable,
            in: &context
        ) { generator, context, value in
            generator.emitBodyWithUsingIfNeeded(
                usingCount: isUsingDeclaration ? 1 : 0,
                hasAwaitUsing: isAwaitUsingDeclaration,
                emitBody: { generator, context in
                    generator.emitForOfBody(
                        node,
                        value: value,
                        dst,
                        isUsingDeclaration: isUsingDeclaration,
                        isAwaitUsingDeclaration: isAwaitUsingDeclaration,
                        in: &context
                    )
                },
                in: &context
            )
        }
        popLexicalScope(scopeNode, in: &context)
        emitProfileControlFlow(profilerEndOffset(node.statement), in: &context)
    }

    private mutating func emitForOfBody(
        _ node: EnumerationStatement,
        value: RegisterID,
        _ dst: RegisterID?,
        isUsingDeclaration: Bool,
        isAwaitUsingDeclaration: Bool,
        in context: inout GeneratorContext
    ) {
        switch arena.value[node.lexpr].kind {
        case .resolve(let resolve):
            let ident = identifier(resolve.identifier, in: &context)
            let variable = variable(ident, in: &context)
            if let local = variable.local {
                if variable.isReadOnly && !isUsingDeclaration {
                    _ = emitReadOnlyExceptionIfNeeded(variable, in: &context)
                }
                _ = move(local, value, in: &context)
            } else {
                let data = node.exceptionData
                if ecmaMode.isStrict() {
                    emitExpressionInfo(
                        divot: data.divot,
                        divotStart: data.divotStart,
                        divotEnd: data.divotEnd,
                        in: &context
                    )
                }
                if variable.isReadOnly && !isUsingDeclaration {
                    _ = emitReadOnlyExceptionIfNeeded(variable, in: &context)
                }
                let scope = emitResolveScope(nil, variable, in: &context)
                if let scope { scratch.value.registers.retainUse(scope) }
                defer { if let scope { scratch.value.registers.releaseUse(scope) } }
                emitExpressionInfo(divot: data.divot, divotStart: data.divotStart, divotEnd: data.divotEnd, in: &context)
                emitPutToScope(
                    scope,
                    variable,
                    value: value,
                    ecmaMode.isStrict() ? JSC.ThrowIfNotFound : JSC.DoNotThrowIfNotFound,
                    isUsingDeclaration ? .ConstInitialization : .NotInitialization,
                    in: &context
                )
            }
            let position = arena.value[node.lexpr].position
            emitProfileType(
                value,
                variable,
                startDivot: position,
                endDivot: advanced(position, by: UInt32(ident.length())),
                in: &context
            )
            if isUsingDeclaration {
                emitPrepareDisposable(
                    value,
                    divot: node.exceptionData.divotStart,
                    isAsync: isAwaitUsingDeclaration,
                    in: &context
                )
            }

        case .dotAccessor(let assignNode):
            let base = unwrap(emitNode(assignNode.base, in: &context))
            scratch.value.registers.retainUse(base)
            defer { scratch.value.registers.releaseUse(base) }
            let data = assignNode.exceptionData
            emitExpressionInfo(divot: data.divot, divotStart: data.divotStart, divotEnd: data.divotEnd, in: &context)
            emitPutProperty(assignNode, at: arena.value[node.lexpr].position, base: base, value: value, in: &context)
            emitProfileType(value, startDivot: data.divotStart, endDivot: data.divotEnd, in: &context)

        case .bracketAccessor(let assignNode):
            let base = unwrap(emitNode(assignNode.base, in: &context))
            scratch.value.registers.retainUse(base)
            defer { scratch.value.registers.releaseUse(base) }
            let subscriptRegister = unwrap(emitNodeForProperty(assignNode.subscript, in: &context))

            let data = assignNode.exceptionData
            emitExpressionInfo(divot: data.divot, divotStart: data.divotStart, divotEnd: data.divotEnd, in: &context)
            if assignNode.base.kind(in: arena.value.expressions).isSuperNode {
                let thisValue = ensureThis(in: &context)
                scratch.value.registers.retainUse(thisValue)
                defer { scratch.value.registers.releaseUse(thisValue) }
                emitPutByVal(base, thisValue: thisValue, property: subscriptRegister, value: value, in: &context)
            } else {
                emitPutByVal(base, property: subscriptRegister, value: value, in: &context)
            }
            emitProfileType(value, startDivot: data.divotStart, endDivot: data.divotEnd, in: &context)

        case .destructuringAssignment(let assignNode):
            bindValue(assignNode.bindings, value, in: &context)

        default:
            preconditionFailure("the left side of a for-of is a reference")
        }
        emitProfileControlFlow(arena.value[node.statement].header.startOffset, in: &context)
        emitNode(dst, node.statement, in: &context)
    }

    /// `ThrowableExpressionData::emitThrowReferenceError`, whose result no statement reads.
    fileprivate mutating func emitThrowReferenceError(
        _ data: ThrowableExpressionData,
        _ message: StaticErrorMessage,
        in context: inout GeneratorContext
    ) {
        emitExpressionInfo(divot: data.divot, divotStart: data.divotStart, divotEnd: data.divotEnd, in: &context)
        emitThrowReferenceError(message, in: &context)
        _ = newTemporary(in: &context)
    }

    // MARK: Continue, break, return

    fileprivate mutating func emitContinueBytecode(
        _ node: JumpStatement,
        endOffset: Int32,
        in context: inout GeneratorContext
    ) {
        guard let scope = continueTarget(labelName(node.identifier, in: &context)) else {
            preconditionFailure("a continue has a target")
        }

        let scopeDepth = scratch.value.labelScopes[scope].scopeDepth
        let hasFinally = emitJumpViaFinallyIfNeeded(
            targetLabelScopeDepth: scopeDepth,
            continueLabel(scope),
            in: &context
        )
        if !hasFinally {
            let lexicalScopeIndex = labelScopeDepthToLexicalScopeIndex(scopeDepth)
            restoreScopeRegister(lexicalScopeIndex, in: &context)
            emitJump(continueLabel(scope), in: &context)
        }

        emitProfileControlFlow(endOffset, in: &context)
    }

    fileprivate mutating func emitBreakBytecode(
        _ node: JumpStatement,
        endOffset: Int32,
        in context: inout GeneratorContext
    ) {
        guard let scope = breakTarget(labelName(node.identifier, in: &context)) else {
            preconditionFailure("a break has a target")
        }

        let scopeDepth = scratch.value.labelScopes[scope].scopeDepth
        let hasFinally = emitJumpViaFinallyIfNeeded(targetLabelScopeDepth: scopeDepth, breakLabel(scope), in: &context)
        if !hasFinally {
            let lexicalScopeIndex = labelScopeDepthToLexicalScopeIndex(scopeDepth)
            restoreScopeRegister(lexicalScopeIndex, in: &context)
            emitJump(breakLabel(scope), in: &context)
        }

        emitProfileControlFlow(endOffset, in: &context)
    }

    fileprivate mutating func emitReturnBytecode(
        _ node: ReturnStatement,
        _ header: NodeHeader,
        _ dst: RegisterID?,
        in context: inout GeneratorContext
    ) {
        assert(codeType == JSC.FunctionCode)

        let dst = dst.isIgnoredResult ? nil : dst

        var returnRegister: RegisterID
        if let value = node.value {
            // When in a finally scope, we must not use tail call optimization because
            // the finally block must execute before actually returning.
            if hasFinallyScopes {
                returnRegister = unwrap(emitNode(dst, value, in: &context))
            } else {
                returnRegister = unwrap(emitNodeInTailPositionFromReturnNode(dst, value, in: &context))
            }
            scratch.value.registers.retainUse(returnRegister)
            if parseMode == .AsyncGeneratorBodyMode {
                let awaited = unwrap(emitAwait(newTemporary(in: &context), returnRegister, header.position, in: &context))
                scratch.value.registers.retainUse(awaited)
                scratch.value.registers.releaseUse(returnRegister)
                returnRegister = awaited
            }
        } else {
            returnRegister = unwrap(emitLoadUndefined(dst, in: &context))
            scratch.value.registers.retainUse(returnRegister)
        }
        defer { scratch.value.registers.releaseUse(returnRegister) }

        emitProfileType(
            returnRegister,
            JSC.ProfileTypeBytecodeFunctionReturnStatement,
            startDivot: node.exceptionData.divotStart,
            endDivot: node.exceptionData.divotEnd,
            in: &context
        )

        let hasFinally = emitReturnViaFinallyIfNeeded(returnRegister, in: &context)
        if !hasFinally {
            emitWillLeaveCallFrameDebugHook(in: &context)
            _ = emitReturn(returnRegister, in: &context)
        }

        emitProfileControlFlow(header.endOffset, in: &context)
        // Emitting an unreachable return here is needed in case this op_profile_control_flow is the
        // last opcode in a CodeBlock because a CodeBlock's instructions must end with a terminal opcode.
        if shouldEmitControlFlowProfilerHooks {
            _ = emitReturn(unwrap(emitLoadUndefined(nil, in: &context)), in: &context)
        }
    }

    // MARK: With, label, throw

    fileprivate mutating func emitWithBytecode(
        _ node: WithStatement,
        _ dst: RegisterID?,
        in context: inout GeneratorContext
    ) {
        let scope = unwrap(emitNode(node.expr, in: &context))
        scratch.value.registers.retainUse(scope)
        defer { scratch.value.registers.releaseUse(scope) }
        var divotStart = node.divot
        divotStart.offset -= Int32(bitPattern: node.expressionLength)
        emitExpressionInfo(divot: node.divot, divotStart: divotStart, divotEnd: node.divot, in: &context)
        _ = emitPushWithScope(scope, in: &context)
        if shouldBeConcernedWithCompletionValue && arena.value.hasEarlyBreakOrContinue(node.statement) {
            emitLoadUndefined(dst, in: &context)
        }
        emitNodeInTailPosition(dst, node.statement, in: &context)
        emitPopWithScope(in: &context)
    }

    fileprivate mutating func emitLabelBytecode(
        _ node: LabelStatement,
        _ dst: RegisterID?,
        in context: inout GeneratorContext
    ) {
        let name = labelName(node.name, in: &context)
        assert(breakTarget(name) == nil)

        let scope = newLabelScope(.namedLabel, name: name)
        defer { scratch.value.labelScopes.releaseUse(scope) }
        emitNodeInTailPosition(dst, node.statement, in: &context)

        emitLabel(breakLabel(scope), in: &context)
    }

    fileprivate mutating func emitThrowBytecode(
        _ node: ThrowStatement,
        endOffset: Int32,
        in context: inout GeneratorContext
    ) {
        let expr = unwrap(emitNode(node.expr, in: &context))
        scratch.value.registers.retainUse(expr)
        defer { scratch.value.registers.releaseUse(expr) }
        let data = node.exceptionData
        emitExpressionInfo(divot: data.divot, divotStart: data.divotStart, divotEnd: data.divotEnd, in: &context)
        emitThrow(expr, in: &context)

        emitProfileControlFlow(endOffset, in: &context)
    }

    // MARK: Switch

    private enum SwitchKind: UInt8 {
        case unset = 0
        case number = 1
        case string = 2
        case neither = 3
    }

    /// `CaseBlockNode::s_tableSwitchMinimum`.
    private static var tableSwitchMinimum: Int { 3 }

    private mutating func processClauseList(
        _ list: CaseClauseID?,
        _ literalVector: inout UniqueArray<ExprID>,
        _ typeForTable: inout SwitchKind,
        _ singleCharacterSwitch: inout Bool,
        _ minNum: inout Int32,
        _ maxNum: inout Int32,
        in context: inout GeneratorContext
    ) {
        var current = list
        while let id = current {
            let clause = arena.value.statementLists.caseClauses[id]
            current = clause.next
            guard let clauseExpression = clause.expr else {
                preconditionFailure("a case clause has an expression")
            }
            literalVector.append(clauseExpression)
            switch arena.value[clauseExpression].kind {
            case .number(let number):
                let value = number.value
                // truncateDoubleToInt32 and a compare back: -0 is 0, NaN and out-of-range values are not int32.
                guard typeForTable.rawValue & ~SwitchKind.number.rawValue == 0, let intVal = Int32(exactly: value) else {
                    typeForTable = .neither
                    return
                }
                minNum = min(minNum, intVal)
                maxNum = max(maxNum, intVal)
                typeForTable = .number
            case .string(let name):
                if typeForTable.rawValue & ~SwitchKind.string.rawValue != 0 {
                    typeForTable = .neither
                    return
                }
                let value = identifier(name, in: &context)
                singleCharacterSwitch = singleCharacterSwitch && value.length() == 1
                if singleCharacterSwitch {
                    let intVal = Int32(context.singleCharacter(value))
                    minNum = min(minNum, intVal)
                    maxNum = max(maxNum, intVal)
                }
                typeForTable = .string
            default:
                typeForTable = .neither
                return
            }
        }
    }

    private mutating func tryTableSwitch(
        _ node: SwitchStatement,
        _ literalVector: inout UniqueArray<ExprID>,
        _ minNum: inout Int32,
        _ maxNum: inout Int32,
        in context: inout GeneratorContext
    ) -> JSC.SwitchInfo.SwitchType {
        var typeForTable = SwitchKind.unset
        var singleCharacterSwitch = true

        processClauseList(
            node.firstClauses,
            &literalVector,
            &typeForTable,
            &singleCharacterSwitch,
            &minNum,
            &maxNum,
            in: &context
        )
        processClauseList(
            node.secondClauses,
            &literalVector,
            &typeForTable,
            &singleCharacterSwitch,
            &minNum,
            &maxNum,
            in: &context
        )

        if literalVector.count < Self.tableSwitchMinimum {
            return .None
        }

        if typeForTable == .unset || typeForTable == .neither {
            return .None
        }

        // The range is an Int32 difference that wraps for case values more than INT32_MAX apart, and is divided
        // as an unsigned size.
        let range = maxNum &- minNum
        let isDenseEnough =
            range <= 1000
            && UInt(bitPattern: Int(range)) / UInt(literalVector.count) < UInt(options.switchJumpTableAmountThreshold)

        if typeForTable == .number {
            if minNum <= maxNum {
                return isDenseEnough ? .Immediate : .ImmediateList
            }
            return .None
        }

        assert(typeForTable == .string)

        if singleCharacterSwitch {
            if minNum <= maxNum {
                return isDenseEnough ? .Character : .CharacterList
            }
        }

        return .String
    }

    private mutating func emitCaseClauseBytecode(
        _ clause: CaseClauseID,
        _ dst: RegisterID?,
        in context: inout GeneratorContext
    ) {
        let node = arena.value.statementLists.caseClauses[clause]
        emitProfileControlFlow(node.startOffset, in: &context)
        guard let statements = node.statements else { return }
        emitSourceElementsBytecode(statements, dst, in: &context)
    }

    // The clause lists come from the scratch's pool of emptied ones and go back to it, keeping their storage: a switch
    // in a clause takes another pair.
    private mutating func emitCaseBlockBytecode(
        _ node: SwitchStatement,
        switchExpression: RegisterID,
        _ dst: RegisterID?,
        in context: inout GeneratorContext
    ) {
        var clauses =
            scratch.value.spareSwitchClauses.isEmpty ? SwitchClauses() : scratch.value.spareSwitchClauses.removeLast()
        assert(clauses.labels.isEmpty && clauses.expressions.isEmpty)
        emitCaseBlockBytecode(
            node,
            switchExpression: switchExpression,
            dst,
            labelVector: &clauses.labels,
            literalVector: &clauses.expressions,
            in: &context
        )
        for position in clauses.labels.indices {
            sink.labels.releaseUse(clauses.labels[position])
        }
        clauses.labels.removeAll()
        clauses.expressions.removeAll()
        scratch.value.spareSwitchClauses.append(clauses)
    }

    private mutating func emitCaseBlockBytecode(
        _ node: SwitchStatement,
        switchExpression: RegisterID,
        _ dst: RegisterID?,
        labelVector: inout UniqueArray<Label>,
        literalVector: inout UniqueArray<ExprID>,
        in context: inout GeneratorContext
    ) {
        var minNum = Int32.max
        var maxNum = Int32.min
        let switchType = tryTableSwitch(node, &literalVector, &minNum, &maxNum, in: &context)

        let defaultLabel = newLabel()
        defer { sink.labels.releaseUse(defaultLabel) }
        if switchType != .None {
            // Prepare the various labels
            labelVector.reserveCapacity(literalVector.count)
            for _ in 0..<literalVector.count {
                labelVector.append(newLabel())
            }
            beginSwitch(switchExpression, switchType, in: &context)
        } else {
            // Setup jumps
            for list in [node.firstClauses, node.secondClauses] {
                var current = list
                while let id = current {
                    let clause = arena.value.statementLists.caseClauses[id]
                    current = clause.next
                    guard let expr = clause.expr else {
                        preconditionFailure("a case clause has an expression")
                    }
                    let clauseVal = unwrap(emitNode(expr, in: &context))
                    scratch.value.registers.retainUse(clauseVal)
                    defer { scratch.value.registers.releaseUse(clauseVal) }
                    let clauseLabel = newLabel()
                    labelVector.append(clauseLabel)
                    let isEqual = emitEqualityOp(
                        .stricteq,
                        dst: newTemporary(in: &context),
                        clauseVal,
                        switchExpression,
                        in: &context
                    )
                    emitJumpIfTrue(isEqual, clauseLabel, in: &context)
                }
            }
            emitJump(defaultLabel, in: &context)
        }

        var i = 0
        var current = node.firstClauses
        while let id = current {
            emitLabel(labelVector[i], in: &context)
            i += 1
            emitCaseClauseBytecode(id, dst, in: &context)
            current = arena.value.statementLists.caseClauses[id].next
        }

        if let defaultClause = node.defaultClause {
            emitLabel(defaultLabel, in: &context)
            emitCaseClauseBytecode(defaultClause, dst, in: &context)
        }

        current = node.secondClauses
        while let id = current {
            emitLabel(labelVector[i], in: &context)
            i += 1
            emitCaseClauseBytecode(id, dst, in: &context)
            current = arena.value.statementLists.caseClauses[id].next
        }
        if node.defaultClause == nil {
            emitLabel(defaultLabel, in: &context)
        }

        assert(i == labelVector.count)
        if switchType != .None {
            assert(labelVector.count == literalVector.count)
            endSwitch(labelVector, literalVector, defaultLabel: defaultLabel, min: minNum, max: maxNum, in: &context)
        }
    }

    fileprivate mutating func emitSwitchBytecode(
        _ node: SwitchStatement,
        _ dst: RegisterID?,
        endOffset: Int32,
        in context: inout GeneratorContext
    ) {
        if shouldBeConcernedWithCompletionValue {
            emitLoadUndefined(dst, in: &context)
        }

        let scope = newLabelScope(.switch)
        defer { scratch.value.labelScopes.releaseUse(scope) }

        let r0 = unwrap(emitNode(node.expr, in: &context))
        scratch.value.registers.retainUse(r0)
        defer { scratch.value.registers.releaseUse(r0) }

        let scopeNode = environmentNode(node.lexicalVariables, node.functionStack)
        _ = pushLexicalScope(scopeNode, .letConstScope, .doNotOptimize, .isNested, in: &context)

        emitBodyWithUsingIfNeeded(node.lexicalVariables, in: &context) { generator, context in
            generator.emitCaseBlockBytecode(node, switchExpression: r0, dst, in: &context)
        }

        popLexicalScope(scopeNode, in: &context)

        emitLabel(breakLabel(scope), in: &context)
        emitProfileControlFlow(endOffset, in: &context)
    }

    // MARK: Try

    fileprivate mutating func emitTryBytecode(
        _ node: TryStatement,
        _ dst: RegisterID?,
        in context: inout GeneratorContext
    ) {
        // NOTE: The catch and finally blocks must be labeled explicitly, so the
        // optimizer knows they may be jumped to from anywhere.
        assert(node.catchBlock != nil || node.finallyBlock != nil)

        var tryCatchDst = dst
        if let tryCatchDst { scratch.value.registers.retainUse(tryCatchDst) }
        defer { if let tryCatchDst { scratch.value.registers.releaseUse(tryCatchDst) } }
        if shouldBeConcernedWithCompletionValue {
            if node.finallyBlock != nil {
                let temporary = newRetainedTemporary(in: &context)
                if let tryCatchDst { scratch.value.registers.releaseUse(tryCatchDst) }
                tryCatchDst = temporary
            }

            if node.finallyBlock != nil || arena.value.hasEarlyBreakOrContinue(node.tryBlock) {
                emitLoadUndefined(tryCatchDst, in: &context)
            }
        }

        var catchLabel: Label?
        var catchEndLabel: Label?
        var finallyLabel: Label?
        var finallyEndLabel: Label?
        defer {
            for label in [finallyEndLabel, finallyLabel, catchEndLabel, catchLabel] {
                if let label { sink.labels.releaseUse(label) }
            }
        }
        var finallyContext: FinallyContextID?
        defer { if let finallyContext { releaseFinallyContext(finallyContext) } }

        if node.finallyBlock != nil {
            let label = newLabel()
            finallyLabel = label
            finallyEndLabel = newLabel()

            let newContext = newFinallyContext(finallyLabel: label, in: &context)
            finallyContext = newContext
            pushFinallyControlFlowScope(newContext)
        }
        if node.catchBlock != nil {
            catchLabel = newLabel()
            catchEndLabel = newLabel()
        }

        let tryLabel = newEmittedLabel(in: &context)
        defer { sink.labels.releaseUse(tryLabel) }
        let tryHandlerLabel = node.catchBlock != nil ? catchLabel : finallyLabel
        let tryHandlerType: JSC.HandlerType = node.catchBlock != nil ? .Catch : .Finally
        let tryData = pushTry(start: tryLabel, handlerLabel: unwrap(tryHandlerLabel), tryHandlerType)
        var finallyTryData: TryDataID?
        if node.catchBlock == nil && node.finallyBlock != nil {
            finallyTryData = tryData
        }

        let localScopeCountBeforeTryBlock = localScopeCount

        if tryCatchDst.isIgnoredResult {
            emitNodeInIgnoreResultPosition(node.tryBlock, in: &context)
        } else {
            emitNode(tryCatchDst, node.tryBlock, in: &context)
        }

        if node.catchBlock != nil {
            if let finallyLabel {
                emitJump(finallyLabel, in: &context)
            } else {
                emitJump(unwrap(catchEndLabel), in: &context)
            }
        }

        let tryEndLabel = newEmittedLabel(in: &context)
        defer { sink.labels.releaseUse(tryEndLabel) }
        popTry(tryData, end: tryEndLabel)

        if let catchBlock = node.catchBlock, let catchLabel, let catchEndLabel {
            // Uncaught exception path: the catch block.
            emitLabel(catchLabel, in: &context)
            let thrownValueRegister = newRetainedTemporary(in: &context)
            defer { scratch.value.registers.releaseUse(thrownValueRegister) }
            let completionTypeRegister = finallyContext.flatMap { scratch.value.finallyContexts[$0.index].completionTypeRegister }
            emitOutOfLineCatchHandler(
                thrownValueRegister: thrownValueRegister,
                completionTypeRegister: completionTypeRegister,
                tryData,
                in: &context
            )
            if localScopeCount > localScopeCountBeforeTryBlock {
                restoreScopeRegister(in: &context)
            }

            if let finallyLabel {
                // If the catch block throws an exception and we have a finally block, then the finally
                // block should "catch" that exception.
                finallyTryData = pushTry(start: catchLabel, handlerLabel: finallyLabel, .Finally)
            }

            if let catchPattern = node.catchPattern {
                emitPushCatchScope(
                    node.catchEnvironment,
                    arena.value[catchPattern].isBindingNode ? .catchScopeWithSimpleParameter : .catchScope,
                    in: &context
                )
                bindValue(catchPattern, thrownValueRegister, in: &context)
            }

            emitProfileControlFlow(arena.value[node.tryBlock].header.endOffset + 1, in: &context)

            if shouldBeConcernedWithCompletionValue {
                emitLoadUndefined(tryCatchDst, in: &context)
            }

            if node.finallyBlock != nil {
                if tryCatchDst.isIgnoredResult {
                    emitNodeInIgnoreResultPosition(catchBlock, in: &context)
                } else {
                    emitNode(tryCatchDst, catchBlock, in: &context)
                }
            } else {
                emitNodeInTailPosition(tryCatchDst, catchBlock, in: &context)
            }

            if node.catchPattern != nil {
                emitPopCatchScope(node.catchEnvironment, in: &context)
            }

            if let finallyContext, let finallyLabel {
                emitLoad(scratch.value.finallyContexts[finallyContext.index].completionTypeRegister, .normal, in: &context)
                popTry(unwrap(finallyTryData), end: finallyLabel)
            }

            emitLabel(catchEndLabel, in: &context)
            emitProfileControlFlow(arena.value[catchBlock].header.endOffset + 1, in: &context)
        }

        if let finallyBlock = node.finallyBlock, let finallyContext, let finallyLabel, let finallyEndLabel {
            popFinallyControlFlowScope()

            // Entry to the finally block for CompletionType::Throw to be generated later.
            let completion = scratch.value.finallyContexts[finallyContext.index].completion
            emitOutOfLineFinallyHandler(
                exceptionRegister: unwrap(completion.completionValueRegister),
                completionTypeRegister: unwrap(completion.completionTypeRegister),
                unwrap(finallyTryData),
                in: &context
            )

            // Entry to the finally block for CompletionTypes other than Throw.
            emitLabel(finallyLabel, in: &context)
            if localScopeCount > localScopeCountBeforeTryBlock {
                restoreScopeRegister(in: &context)
            }

            let finallyStartOffset = arena.value[node.catchBlock ?? node.tryBlock].header.endOffset + 1

            // The completion value of a finally block is ignored *just* when it is a normal completion.
            if shouldBeConcernedWithCompletionValue {
                assert(dst != tryCatchDst)
                if arena.value.hasEarlyBreakOrContinue(finallyBlock) {
                    emitLoadUndefined(dst, in: &context)
                }

                emitProfileControlFlow(finallyStartOffset, in: &context)
                emitNodeInTailPosition(dst, finallyBlock, in: &context)

                _ = move(dst, unwrap(tryCatchDst), in: &context)
            } else {
                emitProfileControlFlow(finallyStartOffset, in: &context)
                emitNodeInTailPosition(finallyBlock, in: &context)
            }

            emitFinallyCompletion(finallyContext, normalCompletionLabel: finallyEndLabel, in: &context)
            emitLabel(finallyEndLabel, in: &context)
            emitProfileControlFlow(arena.value[finallyBlock].header.endOffset + 1, in: &context)
        }
    }

    // MARK: The roots of a parse

    /// `m_scopeNode->emitBytecode(*this)`: the code of a program, an eval, a module or a function.
    mutating func emitScopeNodeBytecode(in context: inout GeneratorContext) {
        switch scopeNode.kind {
        case .program, .moduleProgram:
            emitProgramNodeBytecode(in: &context)
        case .eval:
            emitEvalNodeBytecode(in: &context)
        case .function(let function):
            emitFunctionNodeBytecode(function, in: &context)
        }
    }

    private mutating func emitStatementsBytecode(_ dst: RegisterID?, in context: inout GeneratorContext) {
        emitSourceElementsBytecode(scopeNode.statements, dst, in: &context)
    }

    private mutating func emitProgramNodeBytecode(in context: inout GeneratorContext) {
        let startStartOffset = Int32(bitPattern: scopeNode.startStartOffset)
        emitDebugHook(JSC.WillExecuteProgram, JSC.JSTextPosition(startStartOffset), in: &context)

        let dstRegister = newRetainedTemporary(in: &context)
        defer { scratch.value.registers.releaseUse(dstRegister) }
        emitLoadUndefined(dstRegister, in: &context)
        emitProfileControlFlow(startStartOffset, in: &context)

        emitBodyWithUsingIfNeeded(scopeNode.lexicalVariables, in: &context) { generator, context in
            generator.emitStatementsBytecode(dstRegister, in: &context)
        }

        emitDebugHook(JSC.DidExecuteProgram, JSC.JSTextPosition(scopeNode.header.startOffset), in: &context)
        _ = emitReturn(dstRegister, in: &context)
    }

    private mutating func emitEvalNodeBytecode(in context: inout GeneratorContext) {
        emitDebugHook(
            JSC.WillExecuteProgram,
            JSC.JSTextPosition(Int32(bitPattern: scopeNode.startStartOffset)),
            in: &context
        )

        let dstRegister = newRetainedTemporary(in: &context)
        defer { scratch.value.registers.releaseUse(dstRegister) }
        emitLoadUndefined(dstRegister, in: &context)

        emitBodyWithUsingIfNeeded(scopeNode.lexicalVariables, in: &context) { generator, context in
            generator.emitStatementsBytecode(dstRegister, in: &context)
        }

        emitDebugHook(JSC.DidExecuteProgram, scopeNode.header.position, in: &context)
        _ = emitReturn(dstRegister, in: &context)
    }

    // MARK: Function bodies

    /// The function expression a generator or async wrapper's body consists of.
    private func wrappedFunctionExpression() -> ExprID {
        guard let singleStatement = arena.value.singleStatement(of: scopeNode),
            case .expression(let expr) = arena.value[singleStatement].kind
        else {
            preconditionFailure("a wrapper function's body is one expression statement")
        }
        assert(expr.kind(in: arena.value.expressions).isFuncExprNode)
        return expr
    }

    // The wrapped body's own super binding, not the wrapper's: a body that does not use super gets no [[HomeObject]].
    private func wrappedFunctionSuperBinding(_ funcExpr: ExprID, in context: inout GeneratorContext) -> JSC.SuperBinding {
        guard case .funcExpr(let function) = arena.value[funcExpr].kind else {
            preconditionFailure("a wrapper function's body is a function expression")
        }
        return context.functionMetadataSuperBinding(function.metadata.index)
    }

    /// `CallArguments` with `this` undefined and the given arguments, then the call; the result is a new temporary.
    private mutating func emitCallLinkTimeConstant(
        _ constant: JSC.LinkTimeConstant,
        argumentCount: UInt32,
        ignoringResult: Bool = false,
        divot: JSC.JSTextPosition,
        in context: inout GeneratorContext,
        _ setArguments: (inout BytecodeGenerator, inout GeneratorContext, borrowing CallArguments) -> Void
    ) -> RegisterID {
        let function = moveLinkTimeConstant(nil, constant, in: &context)
        scratch.value.registers.retainUse(function)
        defer { scratch.value.registers.releaseUse(function) }
        var arguments = CallArguments(&self, nil, additionalArguments: argumentCount, in: &context)
        setArguments(&self, &context, arguments)
        let result = newTemporary(in: &context)
        if ignoringResult {
            emitCallIgnoreResult(
                result,
                function,
                .noExpectedFunction,
                &arguments,
                divot: divot,
                divotStart: divot,
                divotEnd: divot,
                .no,
                in: &context
            )
        } else {
            scratch.value.registers.retainUse(result)
            _ = emitCall(
                result,
                function,
                .noExpectedFunction,
                &arguments,
                divot: divot,
                divotStart: divot,
                divotEnd: divot,
                .no,
                in: &context
            )
            scratch.value.registers.releaseUse(result)
        }
        arguments.release(in: &self)
        return result
    }

    private mutating func emitFunctionNodeBytecode(
        _ function: ScopeNode.FunctionData,
        in context: inout GeneratorContext
    ) {
        if shouldEmitTypeProfilerHooks {
            // If the parameter list is non simple one, it is handled in bindValue's code.
            if function.parameters.isSimpleParameterList {
                for i in 0..<Int(function.parameters.count) {
                    guard case .binding(let bindingNode) = arena.value[arena.value.parameter(at: i, of: function.parameters).pattern].kind
                    else {
                        preconditionFailure("a simple parameter list holds bindings")
                    }
                    // CallFrame::argumentOffset(i): the argument after `this`.
                    let register = register(for: JSC.virtualRegisterForArgumentIncludingThis(Int32(i) + 1, 0))
                    emitProfileType(
                        register,
                        JSC.ProfileTypeBytecodeFunctionArgument,
                        startDivot: bindingNode.divotStart,
                        endDivot: bindingNode.divotEnd,
                        in: &context
                    )
                }
            }
        }

        let startStartOffset = Int32(bitPattern: scopeNode.startStartOffset)
        emitProfileControlFlow(startStartOffset, in: &context)
        emitDebugHook(JSC.DidEnterCallFrame, JSC.JSTextPosition(startStartOffset), in: &context)

        switch parseMode {
        case .GeneratorWrapperFunctionMode, .GeneratorWrapperMethodMode, .AsyncGeneratorWrapperMethodMode,
            .AsyncGeneratorWrapperFunctionMode:
            let funcExpr = wrappedFunctionExpression()

            let next = newRetainedTemporary(in: &context)
            defer { scratch.value.registers.releaseUse(next) }
            emitNode(next, funcExpr, in: &context)

            if wrappedFunctionSuperBinding(funcExpr, in: &context) == .Needed {
                let homeObject = emitHomeObjectForCallee(in: &context)
                scratch.value.registers.retainUse(homeObject)
                defer { scratch.value.registers.releaseUse(homeObject) }
                emitPutHomeObject(next, homeObject, in: &context)
            }

            if JSC.isGeneratorWrapperParseMode(parseMode) {
                emitPutGeneratorFields(nextFunction: next, in: &context)
            } else {
                assert(JSC.isAsyncGeneratorWrapperParseMode(parseMode))
                emitPutAsyncGeneratorFields(nextFunction: next, in: &context)
            }

            emitDebugHook(JSC.WillLeaveCallFrame, scopeNode.header.position, in: &context)
            _ = emitReturn(unwrap(generatorRegister), in: &context)

        case .AsyncFunctionMode, .AsyncMethodMode, .AsyncArrowFunctionMode:
            let divot = JSC.JSTextPosition(scopeNode.header.startOffset)
            if isAsyncFunctionWithoutAwait {
                emitAsyncFunctionWithoutAwaitBody(divot: divot, in: &context)
            } else {
                emitAsyncFunctionBody(divot: divot, in: &context)
            }

        case .AsyncGeneratorBodyMode, .GeneratorBodyMode:
            let generatorBodyLabel = newLabel()
            defer { sink.labels.releaseUse(generatorBodyLabel) }
            do {
                let normalMode = loadConstant(JSC.JSGenGeneratorResumeMode.NormalMode, in: &context)
                emitJumpIfTrue(
                    emitEqualityOp(
                        .stricteq,
                        dst: newTemporary(in: &context),
                        generatorResumeModeRegister,
                        normalMode,
                        in: &context
                    ),
                    generatorBodyLabel,
                    in: &context
                )

                let throwLabel = newLabel()
                defer { sink.labels.releaseUse(throwLabel) }
                let throwMode = loadConstant(JSC.JSGenGeneratorResumeMode.ThrowMode, in: &context)
                emitJumpIfTrue(
                    emitEqualityOp(
                        .stricteq,
                        dst: newTemporary(in: &context),
                        generatorResumeModeRegister,
                        throwMode,
                        in: &context
                    ),
                    throwLabel,
                    in: &context
                )

                _ = emitReturn(generatorValueRegister, in: &context)

                emitLabel(throwLabel, in: &context)
                emitThrow(generatorValueRegister, in: &context)
            }

            emitLabel(generatorBodyLabel, in: &context)
            emitGeneratorOrAsyncFunctionBody(in: &context)

        case .AsyncArrowFunctionBodyMode, .AsyncFunctionBodyMode:
            emitGeneratorOrAsyncFunctionBody(in: &context)

        default:
            emitBodyWithUsingIfNeeded(scopeNode.lexicalVariables, in: &context) { generator, context in
                generator.emitStatementsBytecode(generator.ignoredResult, in: &context)
            }

            let usingDeclarationCount = context.environmentUsingDeclarationCount(scopeNode.lexicalVariables.index)
            var returnNode: StmtID?

            // Check for a return statement at the end of a function composed of a single block,
            // or a function whose body is a single return statement (arrow function expression body).
            // With using declarations, emitUsingBodyScope ends with a `done` label that needs
            // a terminal, otherwise it collides with the op_catch stubs appended by generate().
            if let singleStatement = arena.value.singleStatement(of: scopeNode), usingDeclarationCount == 0 {
                switch arena.value[singleStatement].kind {
                case .return:
                    returnNode = singleStatement
                case .block(let block):
                    if let lastStatementInBlock = arena.value.lastStatement(of: block),
                        case .return = arena.value[lastStatementInBlock].kind
                    {
                        returnNode = lastStatementInBlock
                    }
                default:
                    break
                }
            }

            // If there is no return we must automatically insert one.
            if returnNode == nil {
                let r0: RegisterID
                if isConstructor && constructorKind != .Naked {
                    r0 = ensureThis(in: &context)
                } else {
                    r0 = unwrap(emitLoadUndefined(nil, in: &context))
                }
                // Do not emit expression info for this profile because it's not in the user's source code.
                emitProfileType(r0, JSC.ProfileTypeBytecodeFunctionReturnStatement, in: &context)
                emitWillLeaveCallFrameDebugHook(in: &context)
                _ = emitReturn(r0, in: &context)
            }
        }
    }

    private mutating func emitGeneratorOrAsyncFunctionBody(in context: inout GeneratorContext) {
        emitBodyWithUsingIfNeeded(scopeNode.lexicalVariables, in: &context) { generator, context in
            generator.emitStatementsBytecode(generator.ignoredResult, in: &context)
        }

        _ = emitReturn(unwrap(emitLoadUndefined(nil, in: &context)), in: &context)
    }

    private mutating func emitAsyncFunctionWithoutAwaitBody(
        divot: JSC.JSTextPosition,
        in context: inout GeneratorContext
    ) {
        // async function without await. In this case, we fully inline entire body into wrapper function since there is no need to resume.
        // This mode optimizes async function in several ways.
        //
        // 1. Do not allocate body function.
        // 2. Due to (2), arguments are not specially captured.
        // 3. Generator is not created because we do not need suspend and resume.
        //
        // We use try-catch-finally to handle the async function semantics:
        // - try: Execute body statements
        // - catch: Reject promise with the exception
        // - finally: Resolve promise with completion value and return promise
        //
        // try {
        //     body
        //     transfer completion-value with completion-type = normal / return
        // } catch (error) {
        //     transfer error with completion-type = throw
        // } finally {
        //     get value with completion-type
        //     if (completion-type === throw)
        //         return @newRejectedPromise(completion-value);
        //     return @newResolvedPromise(completion-value);
        // }
        if parseMode == .AsyncArrowFunctionMode && isThisUsedInInnerArrowFunction() {
            emitLoadThisFromArrowFunctionLexicalEnvironment(in: &context)
        }

        // If async function is just used for a signaling, not having a body, then just convert it to @newResolvedPromise(undefined).
        //
        //     Turn this: async function empty() { }
        //     Into this: function empty() { return @newResolvedPromise(undefined); }
        if arena.value.isEmptyBody(scopeNode) {
            assert(context.environmentUsingDeclarationCount(scopeNode.lexicalVariables.index) == 0)
            assert(!context.environmentHasAwaitUsingDeclaration(scopeNode.lexicalVariables.index))
            let result = emitCallLinkTimeConstant(.newResolvedPromise, argumentCount: 1, divot: divot, in: &context) {
                generator,
                context,
                arguments in
                generator.emitLoadUndefined(arguments.thisRegister, in: &context)
                generator.emitLoadUndefined(arguments.argumentRegister(0), in: &context)
            }
            emitWillLeaveCallFrameDebugHook(in: &context)
            _ = emitReturn(result, in: &context)
            return
        }

        // Set up finally context to capture return values from the body.
        // When a return statement is hit, it stores the value in completionValueRegister
        // and jumps to the finally block.
        let finallyLabel = newLabel()
        defer { sink.labels.releaseUse(finallyLabel) }
        let finallyContextID = newFinallyContext(finallyLabel: finallyLabel, in: &context)
        defer { releaseFinallyContext(finallyContextID) }
        let finallyContext = scratch.value.finallyContexts[finallyContextID.index].completion
        let completionValueRegister = unwrap(finallyContext.completionValueRegister)
        let completionTypeRegister = unwrap(finallyContext.completionTypeRegister)
        pushFinallyControlFlowScope(finallyContextID)
        emitLoadUndefined(completionValueRegister, in: &context)

        // Try block. FinallyContext routes `return V` to finally with completionType=Return
        // and completionValue=V. Normal fallthrough keeps completionType=Normal (its initial value).
        let catchLabel = newLabel()
        defer { sink.labels.releaseUse(catchLabel) }
        let tryStartLabel = newEmittedLabel(in: &context)
        defer { sink.labels.releaseUse(tryStartLabel) }
        let tryData = pushTry(start: tryStartLabel, handlerLabel: catchLabel, .SynthesizedCatch)
        emitBodyWithUsingIfNeeded(scopeNode.lexicalVariables, in: &context) { generator, context in
            generator.emitStatementsBytecode(generator.ignoredResult, in: &context)
        }
        emitJump(finallyLabel, in: &context)
        let tryEndLabel = newEmittedLabel(in: &context)
        defer { sink.labels.releaseUse(tryEndLabel) }
        popTry(tryData, end: tryEndLabel)

        // Catch handler. Runtime populates completionValueRegister with the thrown value.
        emitLabel(catchLabel, in: &context)
        emitOutOfLineCatchHandler(
            thrownValueRegister: completionValueRegister,
            completionTypeRegister: nil,
            tryData,
            in: &context
        )
        emitLoad(completionTypeRegister, .throw, in: &context)

        popFinallyControlFlowScope()

        // Dispatch on completionType: Throw -> rejected, else -> resolved.
        emitLabel(finallyLabel, in: &context)
        do {
            let resolveCase = newLabel()
            defer { sink.labels.releaseUse(resolveCase) }
            let throwType = unwrap(
                emitLoad(nil, JSC.BytecodeGeneratorContext.encodedNumber(CompletionType.throw.rawValue), in: &context)
            )
            scratch.value.registers.retainUse(throwType)
            defer { scratch.value.registers.releaseUse(throwType) }
            emitJumpIfFalse(
                emitEqualityOp(
                    .stricteq,
                    dst: newTemporary(in: &context),
                    completionTypeRegister,
                    throwType,
                    in: &context
                ),
                resolveCase,
                in: &context
            )

            for constant in [JSC.LinkTimeConstant.newRejectedPromise, .newResolvedPromise] {
                if constant == .newResolvedPromise {
                    emitLabel(resolveCase, in: &context)
                }
                let result = emitCallLinkTimeConstant(constant, argumentCount: 1, divot: divot, in: &context) {
                    generator,
                    context,
                    arguments in
                    generator.emitLoadUndefined(arguments.thisRegister, in: &context)
                    _ = generator.move(arguments.argumentRegister(0), completionValueRegister, in: &context)
                }
                emitWillLeaveCallFrameDebugHook(in: &context)
                _ = emitReturn(result, in: &context)
            }
        }
    }

    private mutating func emitAsyncFunctionBody(divot: JSC.JSTextPosition, in context: inout GeneratorContext) {
        // Full async function path with body function and generator infrastructure.
        let funcExpr = wrappedFunctionExpression()

        let next = newRetainedTemporary(in: &context)
        defer { scratch.value.registers.releaseUse(next) }
        emitNode(next, funcExpr, in: &context)

        if wrappedFunctionSuperBinding(funcExpr, in: &context) == .Needed
            || (parseMode == .AsyncArrowFunctionMode && isSuperUsedInInnerArrowFunction())
        {
            let homeObject = emitHomeObjectForCallee(in: &context)
            scratch.value.registers.retainUse(homeObject)
            defer { scratch.value.registers.releaseUse(homeObject) }
            emitPutHomeObject(next, homeObject, in: &context)
        }

        if parseMode == .AsyncArrowFunctionMode && isThisUsedInInnerArrowFunction() {
            emitLoadThisFromArrowFunctionLexicalEnvironment(in: &context)
        }

        let generator = unwrap(generatorRegister)

        // We do not store 'this' in arrow function within constructor,
        // because it might be not initialized, if super is called later.
        let generatorThis: RegisterID
        if !(isDerivedConstructorContext && parseMode == .AsyncArrowFunctionMode) {
            generatorThis = thisRegister
            scratch.value.registers.retainUse(generatorThis)
            _ = emitPutInternalField(
                generator,
                index: context.internalFieldIndex(.GeneratorThis),
                value: generatorThis,
                in: &context
            )
        } else {
            generatorThis = unwrap(emitLoadUndefined(nil, in: &context))
            scratch.value.registers.retainUse(generatorThis)
        }
        defer { scratch.value.registers.releaseUse(generatorThis) }

        _ = emitPutInternalField(generator, index: context.internalFieldIndex(.GeneratorNext), value: next, in: &context)
        let executing = unwrap(
            emitLoad(nil, JSC.BytecodeGeneratorContext.encodedNumber(JSC.JSGenGeneratorState.Executing.rawValue), in: &context)
        )
        _ = emitPutInternalField(
            generator,
            index: context.internalFieldIndex(.GeneratorState),
            value: executing,
            in: &context
        )

        let tryStartLabel = newEmittedLabel(in: &context)
        defer { sink.labels.releaseUse(tryStartLabel) }
        let catchLabel = newLabel()
        defer { sink.labels.releaseUse(catchLabel) }
        let successLabel = newLabel()
        defer { sink.labels.releaseUse(successLabel) }
        let driveLabel = newLabel()
        defer { sink.labels.releaseUse(driveLabel) }

        let tryData = pushTry(start: tryStartLabel, handlerLabel: catchLabel, .SynthesizedCatch)

        var nextResult = newRetainedTemporary(in: &context)
        defer { scratch.value.registers.releaseUse(nextResult) }
        do {
            var nextArguments = CallArguments(&self, nil, additionalArguments: 5, in: &context)
            _ = move(nextArguments.thisRegister, generatorThis, in: &context)
            _ = move(nextArguments.argumentRegister(0), generator, in: &context)
            emitLoad(
                nextArguments.argumentRegister(1),
                JSC.BytecodeGeneratorContext.encodedNumber(JSC.JSGenGeneratorState.Init.rawValue),
                in: &context
            )
            emitLoadUndefined(nextArguments.argumentRegister(2), in: &context)
            emitLoad(
                nextArguments.argumentRegister(3),
                JSC.BytecodeGeneratorContext.encodedNumber(JSC.JSGenGeneratorResumeMode.NormalMode.rawValue),
                in: &context
            )
            emitLoadUndefined(nextArguments.argumentRegister(4), in: &context)

            let result = emitCall(
                nextResult,
                next,
                .noExpectedFunction,
                &nextArguments,
                divot: divot,
                divotStart: divot,
                divotEnd: divot,
                .no,
                in: &context
            )
            scratch.value.registers.retainUse(result)
            scratch.value.registers.releaseUse(nextResult)
            nextResult = result
            nextArguments.release(in: &self)
        }

        do {
            let currentState = emitGetInternalField(
                newTemporary(in: &context),
                base: generator,
                index: context.internalFieldIndex(.GeneratorState),
                in: &context
            )
            scratch.value.registers.retainUse(currentState)
            defer { scratch.value.registers.releaseUse(currentState) }
            let executingState = unwrap(
                emitLoad(nil, JSC.BytecodeGeneratorContext.encodedNumber(JSC.JSGenGeneratorState.Executing.rawValue), in: &context)
            )
            scratch.value.registers.retainUse(executingState)
            defer { scratch.value.registers.releaseUse(executingState) }
            emitJumpIfFalse(
                emitEqualityOp(.stricteq, dst: newTemporary(in: &context), currentState, executingState, in: &context),
                driveLabel,
                in: &context
            )
        }

        let resolvedNextResult = nextResult
        _ = emitCallLinkTimeConstant(
            .resolvePromiseWithFirstResolvingFunctionCallCheck,
            argumentCount: 2,
            ignoringResult: true,
            divot: divot,
            in: &context
        ) { generator, context, arguments in
            generator.emitLoadUndefined(arguments.thisRegister, in: &context)
            _ = generator.move(arguments.argumentRegister(0), generator.unwrap(generator.promiseRegister), in: &context)
            _ = generator.move(arguments.argumentRegister(1), resolvedNextResult, in: &context)
        }
        emitJump(successLabel, in: &context)

        emitLabel(driveLabel, in: &context)
        _ = emitCallLinkTimeConstant(
            .asyncFunctionDrive,
            argumentCount: 2,
            ignoringResult: true,
            divot: divot,
            in: &context
        ) { generator, context, arguments in
            generator.emitLoadUndefined(arguments.thisRegister, in: &context)
            _ = generator.move(arguments.argumentRegister(0), resolvedNextResult, in: &context)
            _ = generator.move(arguments.argumentRegister(1), generator.unwrap(generator.generatorRegister), in: &context)
        }
        emitJump(successLabel, in: &context)

        let tryEndLabel = newEmittedLabel(in: &context)
        defer { sink.labels.releaseUse(tryEndLabel) }
        popTry(tryData, end: tryEndLabel)

        do {
            emitLabel(catchLabel, in: &context)
            let thrownValue = newRetainedTemporary(in: &context)
            defer { scratch.value.registers.releaseUse(thrownValue) }
            emitOutOfLineCatchHandler(
                thrownValueRegister: thrownValue,
                completionTypeRegister: nil,
                tryData,
                in: &context
            )

            _ = emitCallLinkTimeConstant(
                .rejectPromiseWithFirstResolvingFunctionCallCheck,
                argumentCount: 2,
                ignoringResult: true,
                divot: divot,
                in: &context
            ) { generator, context, arguments in
                generator.emitLoadUndefined(arguments.thisRegister, in: &context)
                _ = generator.move(
                    arguments.argumentRegister(0),
                    generator.unwrap(generator.promiseRegister),
                    in: &context
                )
                _ = generator.move(arguments.argumentRegister(1), thrownValue, in: &context)
            }
        }

        emitLabel(successLabel, in: &context)
        emitDebugHook(JSC.WillLeaveCallFrame, scopeNode.header.position, in: &context)
        _ = emitReturn(unwrap(promiseRegister), in: &context)
    }

    // MARK: Function, arrow function and method expressions

    mutating func emitFunctionExpressionBytecode(
        _ node: ExprID,
        _ dst: RegisterID?,
        in context: inout GeneratorContext
    ) -> RegisterID? {
        let dst = finalDestination(dst, in: &context)
        switch arena.value[node].kind {
        case .funcExpr:
            return emitNewFunctionExpression(dst, node, in: &context)
        case .arrowFuncExpr:
            return emitNewArrowFunctionExpression(dst, node, in: &context)
        case .methodDefinition:
            return emitNewMethodDefinition(dst, node, in: &context)
        default:
            preconditionFailure("not a function expression")
        }
    }

    // MARK: Yield and await

    mutating func emitYieldExpressionBytecode(
        _ node: YieldExprNode,
        _ dst: RegisterID?,
        in context: inout GeneratorContext
    ) -> RegisterID? {
        // The argument stays live up to the result's move, so the final destination is a register above it.
        let arg: RegisterID
        let value: RegisterID
        if !node.delegate {
            if let argument = node.argument {
                arg = unwrap(emitNode(argument, in: &context))
            } else {
                arg = unwrap(emitLoadUndefined(nil, in: &context))
            }
            scratch.value.registers.retainUse(arg)
            value = emitYield(arg, in: &context)
        } else {
            guard let argument = node.argument else {
                preconditionFailure("yield* has an argument")
            }
            arg = unwrap(emitNode(argument, in: &context))
            scratch.value.registers.retainUse(arg)
            value = emitDelegateYield(arg, node.exceptionData, in: &context)
        }
        defer { scratch.value.registers.releaseUse(arg) }
        scratch.value.registers.retainUse(value)
        defer { scratch.value.registers.releaseUse(value) }
        if dst.isIgnoredResult {
            return nil
        }
        return move(finalDestination(dst, in: &context), value, in: &context)
    }

    mutating func emitAwaitExpressionBytecode(
        _ node: ExprID,
        _ awaitNode: AwaitExprNode,
        _ dst: RegisterID?,
        in context: inout GeneratorContext
    ) -> RegisterID? {
        let arg = unwrap(emitNode(awaitNode.argument, in: &context))
        scratch.value.registers.retainUse(arg)
        defer { scratch.value.registers.releaseUse(arg) }
        return emitAwait(dst ?? newTemporary(in: &context), arg, arena.value[node].position, in: &context)
    }

    // MARK: Class fields

    fileprivate mutating func emitDefineFieldBytecode(
        _ node: DefineFieldStatement,
        _ position: JSC.JSTextPosition,
        in context: inout GeneratorContext
    ) {
        let value = newRetainedTemporary(in: &context)
        defer { scratch.value.registers.releaseUse(value) }
        var shouldSetFunctionName = false
        let ident = identifier(node.identifier, in: &context)

        if let assign = node.assign {
            emitNode(value, assign, in: &context)
            shouldSetFunctionName = self.shouldSetFunctionName(assign, in: &context)
            if shouldSetFunctionName && node.type != .computedName {
                emitSetFunctionName(value, ident, in: &context)
            }
        } else {
            emitLoadUndefined(value, in: &context)
        }

        switch node.type {
        case .name:
            withStrictMode { generator in
                if let index = Optional(fromCxx: context.parseIndex(ident)) {
                    let propertyName = generator.unwrap(
                        generator.emitLoad(nil, JSC.BytecodeGeneratorContext.encodedNumber(index), in: &context)
                    )
                    generator.scratch.value.registers.retainUse(propertyName)
                    defer { generator.scratch.value.registers.releaseUse(propertyName) }
                    _ = generator.emitDirectPutByVal(
                        generator.thisRegister,
                        property: propertyName,
                        value: value,
                        in: &context
                    )
                } else {
                    _ = generator.emitDirectPutById(generator.thisRegister, property: ident, value: value, in: &context)
                }
            }

        case .privateName:
            let variable = variable(ident, in: &context)
            assert(variable.local == nil, "Private Field names must be stored in captured variables")

            emitExpressionInfo(
                divot: position,
                divotStart: position,
                divotEnd: advanced(position, by: UInt32(ident.length())),
                in: &context
            )
            let privateName = emitLoadPrivateName(variable, in: &context)
            scratch.value.registers.retainUse(privateName)
            defer { scratch.value.registers.releaseUse(privateName) }
            emitDefinePrivateField(thisRegister, property: privateName, value: value, in: &context)

        case .computedName:
            // For ComputedNames, the expression has already been evaluated earlier during evaluation of a ClassExprNode.
            // Here, `m_ident` refers to private symbol ID in a class lexical scope, containing the value already converted to an Expression.
            let variable = variable(ident, in: &context)
            assert(variable.local == nil, "Computed names must be stored in captured variables")

            emitExpressionInfo(divot: position, divotStart: position, divotEnd: advanced(position, by: 1), in: &context)
            let scope = emitResolveScope(nil, variable, in: &context)
            if let scope { scratch.value.registers.retainUse(scope) }
            defer { if let scope { scratch.value.registers.releaseUse(scope) } }
            let privateName = newRetainedTemporary(in: &context)
            defer { scratch.value.registers.releaseUse(privateName) }
            _ = emitGetFromScope(privateName, scope: scope, variable, JSC.ThrowIfNotFound, in: &context)
            if shouldSetFunctionName {
                emitSetFunctionName(value, privateName, in: &context)
            }
            emitProfileType(
                privateName,
                variable,
                startDivot: position,
                endDivot: advanced(position, by: UInt32(ident.length())),
                in: &context
            )
            withStrictMode { generator in
                _ = generator.emitDirectPutByVal(
                    generator.thisRegister,
                    property: privateName,
                    value: value,
                    in: &context
                )
            }
        }
    }

    // MARK: Classes

    @inline(never)
    mutating func emitClassExpressionBytecode(
        _ node: ExprID,
        _ dst: RegisterID?,
        in context: inout GeneratorContext
    ) -> RegisterID? {
        guard case .classExpr(let classID) = arena.value[node].kind else {
            preconditionFailure("not a class expression")
        }
        let classNode = arena.value[classID]
        let position = arena.value[node].position
        return withStrictMode { generator in
            generator.emitClassExpression(classNode, position, dst, in: &context)
        }
    }

    private mutating func emitClassExpression(
        _ node: ClassExprNode,
        _ position: JSC.JSTextPosition,
        _ dst: RegisterID?,
        in context: inout GeneratorContext
    ) -> RegisterID? {
        if !node.name.isNull {
            pushClassHeadLexicalScope(node.classHeadEnvironment, in: &context)
        }

        // Class heritage must be evaluated outside of private fields access.
        var superclass: RegisterID?
        defer { if let superclass { scratch.value.registers.releaseUse(superclass) } }
        if let classHeritage = node.classHeritage {
            let temporary = newRetainedTemporary(in: &context)
            superclass = temporary
            emitNode(temporary, classHeritage, in: &context)
        }

        if node.needsLexicalScope {
            _ = pushLexicalScope(node.environment, .classScope, .optimize, .isNested, in: &context)
        }

        let environment = node.environment.lexicalVariables.index
        let hasPrivateNames = context.environmentHasPrivateNames(environment)
        let shouldEmitPrivateBrand = context.environmentHasInstancePrivateMethodOrAccessor(environment)
        let shouldInstallBrandOnConstructor = context.environmentHasStaticPrivateMethodOrAccessor(environment)
        if hasPrivateNames {
            pushPrivateAccessNames(context.environmentPrivateNames(environment), in: &context)
        }
        if shouldEmitPrivateBrand {
            emitCreatePrivateBrand(divot: position, divotStart: position, divotEnd: position, in: &context)
        }

        var constructor = tempDestination(dst, in: &context)
        scratch.value.registers.retainUse(constructor)
        defer { scratch.value.registers.releaseUse(constructor) }
        var needsHomeObject = false

        let needsClassFieldInitializer: JSC.NeedsClassFieldInitializer = arena.value.hasInstanceFields(node) ? .Yes : .No
        let privateBrandRequirement: JSC.PrivateBrandRequirement = shouldEmitPrivateBrand ? .Needed : .None
        let ecmaName = identifier(node.ecmaName, in: &context)
        let classSource = JSC.JSParseExtent(
            start: node.classSource.startOffset,
            length: node.classSource.endOffset - node.classSource.startOffset
        )
        let newConstructor: RegisterID
        if let constructorExpression = node.constructorExpression {
            // A written constructor is a method definition; both function expression kinds are taken.
            let funcExpr: BaseFuncExprNode
            switch arena.value[constructorExpression].kind {
            case .funcExpr(let function), .methodDefinition(let function):
                funcExpr = function
            default:
                preconditionFailure("a class constructor is a function expression")
            }
            let metadata = funcExpr.metadata.index
            context.setFunctionMetadataEcmaName(metadata, ecmaName)
            context.setFunctionMetadataClassSource(metadata, classSource)
            context.setFunctionMetadataNeedsClassFieldInitializer(metadata, needsClassFieldInitializer == .Yes)
            context.setFunctionMetadataPrivateBrandRequirement(metadata, privateBrandRequirement)
            newConstructor = unwrap(emitNode(constructor, constructorExpression, in: &context))
            needsHomeObject = node.classHeritage != nil || context.functionMetadataSuperBinding(metadata) == .Needed
        } else {
            newConstructor = emitNewDefaultConstructor(
                constructor,
                node.classHeritage != nil ? .Extends : .Base,
                name: identifier(node.name, in: &context),
                ecmaName: ecmaName,
                classSource: classSource,
                needsClassFieldInitializer,
                privateBrandRequirement,
                in: &context
            )
        }
        scratch.value.registers.retainUse(newConstructor)
        scratch.value.registers.releaseUse(constructor)
        constructor = newConstructor

        if shouldInstallBrandOnConstructor {
            emitInstallPrivateClassBrand(constructor, in: &context)
        }

        let prototype = emitNewObject(newTemporary(in: &context), in: &context)
        scratch.value.registers.retainUse(prototype)
        defer { scratch.value.registers.releaseUse(prototype) }

        if let superclass {
            let protoParent = newRetainedTemporary(in: &context)
            defer { scratch.value.registers.releaseUse(protoParent) }
            emitLoad(protoParent, JSC.BytecodeGeneratorContext.encodedNull(), in: &context)

            let superclassIsNullLabel = newLabel()
            defer { sink.labels.releaseUse(superclassIsNullLabel) }
            emitJumpIfTrue(emitIsNull(newTemporary(in: &context), superclass, in: &context), superclassIsNullLabel, in: &context)

            let superclassIsConstructorLabel = newLabel()
            defer { sink.labels.releaseUse(superclassIsConstructorLabel) }
            emitJumpIfTrue(
                emitIsConstructor(newTemporary(in: &context), superclass, in: &context),
                superclassIsConstructorLabel,
                in: &context
            )
            let data = node.exceptionData
            emitExpressionInfo(divot: data.divot, divotStart: data.divotStart, divotEnd: data.divotEnd, in: &context)
            emitThrowTypeError(.superclassNotConstructor, in: &context)
            emitLabel(superclassIsConstructorLabel, in: &context)
            _ = emitGetById(protoParent, base: superclass, property: context.commonIdentifier(.Prototype), in: &context)

            // never actually throws
            _ = emitDirectSetPrototypeOf(
                .throw,
                base: constructor,
                prototype: superclass,
                divot: position,
                divotStart: position,
                divotEnd: position,
                in: &context
            )
            emitLabel(superclassIsNullLabel, in: &context)
            _ = emitDirectSetPrototypeOf(
                .throw,
                base: prototype,
                prototype: protoParent,
                divot: data.divot,
                divotStart: data.divotStart,
                divotEnd: data.divotEnd,
                in: &context
            )
        }

        if needsHomeObject {
            emitPutHomeObject(constructor, prototype, in: &context)
        }

        let constructorNameRegister = loadConstant(context.commonIdentifier(.Constructor), in: &context)
        scratch.value.registers.retainUse(constructorNameRegister)
        defer { scratch.value.registers.releaseUse(constructorNameRegister) }
        emitCallDefineProperty(
            prototype,
            propertyNameRegister: constructorNameRegister,
            valueRegister: constructor,
            getterRegister: nil,
            setterRegister: nil,
            options: PropertyDescriptorOption.propertyConfigurable.rawValue
                | PropertyDescriptorOption.propertyWritable.rawValue,
            position,
            in: &context
        )

        let prototypeNameRegister = loadConstant(context.commonIdentifier(.Prototype), in: &context)
        scratch.value.registers.retainUse(prototypeNameRegister)
        defer { scratch.value.registers.releaseUse(prototypeNameRegister) }
        emitCallDefineProperty(
            constructor,
            propertyNameRegister: prototypeNameRegister,
            valueRegister: prototype,
            getterRegister: nil,
            setterRegister: nil,
            options: 0,
            position,
            in: &context
        )

        var staticElementDefinitions = UniqueArray<ClassElementDefinition>()
        if let classElements = node.classElements {
            emitDeclarePrivateFieldNames(classElements, scope: unwrap(scopeRegister), in: &context)

            var instanceElementDefinitions = UniqueArray<ClassElementDefinition>()
            _ = emitDefineClassElements(
                classElements,
                constructor: constructor,
                prototype: prototype,
                instanceElementDefinitions: &instanceElementDefinitions,
                staticElementDefinitions: &staticElementDefinitions,
                in: &context
            )
            if !instanceElementDefinitions.isEmpty {
                let instanceFieldInitializer = emitNewClassFieldInitializerFunction(
                    newTemporary(in: &context),
                    instanceElementDefinitions,
                    isDerived: node.classHeritage != nil,
                    in: &context
                )
                scratch.value.registers.retainUse(instanceFieldInitializer)
                defer { scratch.value.registers.releaseUse(instanceFieldInitializer) }

                // FIXME: Skip this if the initializer function isn't going to need a home object (no eval or super properties)
                // https://bugs.webkit.org/show_bug.cgi?id=196867
                emitPutHomeObject(instanceFieldInitializer, prototype, in: &context)

                _ = emitDirectPutById(
                    constructor,
                    property: context.commonIdentifier(.InstanceFieldInitializerPrivateName),
                    value: instanceFieldInitializer,
                    in: &context
                )
            }
        }

        if !node.name.isNull {
            let classNameVar = variable(identifier(node.name, in: &context), in: &context)
            precondition(classNameVar.isResolved)
            let scope = emitResolveScope(nil, classNameVar, in: &context)
            if let scope { scratch.value.registers.retainUse(scope) }
            defer { if let scope { scratch.value.registers.releaseUse(scope) } }
            emitPutToScope(scope, classNameVar, value: constructor, JSC.ThrowIfNotFound, .Initialization, in: &context)
        }

        if !staticElementDefinitions.isEmpty {
            let staticFieldInitializer = emitNewClassFieldInitializerFunction(
                newTemporary(in: &context),
                staticElementDefinitions,
                isDerived: node.classHeritage != nil,
                in: &context
            )
            scratch.value.registers.retainUse(staticFieldInitializer)
            defer { scratch.value.registers.releaseUse(staticFieldInitializer) }
            // FIXME: Skip this if the initializer function isn't going to need a home object (no eval or super properties)
            // https://bugs.webkit.org/show_bug.cgi?id=196867
            emitPutHomeObject(staticFieldInitializer, constructor, in: &context)

            var arguments = CallArguments(&self, nil, in: &context)
            _ = move(arguments.thisRegister, constructor, in: &context)
            emitCallIgnoreResult(
                newTemporary(in: &context),
                staticFieldInitializer,
                .noExpectedFunction,
                &arguments,
                divot: position,
                divotStart: position,
                divotEnd: position,
                .no,
                in: &context
            )
            arguments.release(in: &self)
        }

        if hasPrivateNames {
            popPrivateAccessNames()
        }

        if node.needsLexicalScope {
            popLexicalScope(node.environment, in: &context)
        }

        if !node.name.isNull {
            popClassHeadLexicalScope(node.classHeadEnvironment, in: &context)
        }

        return move(finalDestination(dst, constructor, in: &context), constructor, in: &context)
    }
}
