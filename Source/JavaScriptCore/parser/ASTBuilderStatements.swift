// Copyright (C) 2026 Apple Inc. All rights reserved.
//
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions
// are met:
// 1. Redistributions of source code must retain the above copyright
//    notice, this list of conditions and the following disclaimer.
// 2. Redistributions in binary form must reproduce the above copyright
//    notice, this list of conditions and the following disclaimer in the
//    documentation and/or other materials provided with the distribution.
//
// THIS SOFTWARE IS PROVIDED BY APPLE INC. AND ITS CONTRIBUTORS ``AS IS''
// AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO,
// THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR
// PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL APPLE INC. OR ITS CONTRIBUTORS
// BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
// CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
// SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
// INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
// CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
// ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF

internal import JSCSwiftBoundary

// The rest of ASTBuilder: statements, functions, classes, patterns and module items, over the arena (ASTArena.swift) and
// the function metadata, environments and source ranges the C++ side keeps (the facade). The `Node` layer at the end
// is the TreeBuilder surface; each member of it unwraps its handles and calls the typed member of the same name above it.

// MARK: Positions

// MARK: Statements

extension ASTBuilder {
    mutating func createSourceElements() -> SourceElementsID {
        arena.makeSourceElements()
    }

    mutating func appendStatement(_ elements: SourceElementsID, _ statement: StmtID) {
        arena.append(statement, to: elements)
    }

    /// A statement made at `location`, whose start offset is its location's or `startOffset`.
    private mutating func makeStatement(
        _ kind: StatementKind,
        _ location: JSC.JSTokenLocation,
        startOffset: Int32? = nil
    ) -> StmtID {
        arena.makeStatement(kind, at: location, startOffset: startOffset)
    }

    private static func startOffset(_ location: JSC.JSTokenLocation) -> Int32 {
        Int32(bitPattern: location.startOffset)
    }

    mutating func createEmptyStatement(_ location: JSC.JSTokenLocation) -> StmtID {
        arena.makeStatement(.empty, at: location)
    }

    mutating func createDeclarationStatement(_ location: JSC.JSTokenLocation, _ expr: ExprID) -> StmtID {
        makeStatement(.declaration(expr), location, startOffset: Self.startOffset(location))
    }

    mutating func createExprStatement(
        _ location: JSC.JSTokenLocation,
        _ expr: ExprID,
        _ start: JSC.JSTextPosition
    ) -> StmtID {
        makeStatement(.expression(expr), location, startOffset: start.offset)
    }

    mutating func createBlockStatement(
        _ facade: inout JSC.JSParseFacade,
        _ location: JSC.JSTokenLocation,
        _ elements: SourceElementsID?,
        _ lexicalVariables: JSC.JSParseEnvironment,
        _ functionStack: JSC.JSParseFunctionStack
    ) -> StmtID {
        let block = BlockStatement(
            statements: elements,
            lexicalVariables: adoptEnvironment(&facade, lexicalVariables),
            functionStack: adoptFunctionStack(&facade, functionStack)
        )
        return makeStatement(.block(block), location, startOffset: Self.startOffset(location))
    }

    mutating func createIfStatement(
        _ location: JSC.JSTokenLocation,
        _ condition: ExprID,
        _ trueBlock: StmtID,
        _ falseBlock: StmtID?
    ) -> StmtID {
        makeStatement(
            .ifElse(IfElseStatement(condition: condition, ifBlock: trueBlock, elseBlock: falseBlock)),
            location,
            startOffset: Self.startOffset(location)
        )
    }

    mutating func createForLoop(
        _ facade: inout JSC.JSParseFacade,
        _ location: JSC.JSTokenLocation,
        _ initializer: ExprID?,
        _ condition: ExprID?,
        _ iter: ExprID?,
        _ statements: StmtID,
        _ lexicalVariables: JSC.JSParseEnvironment,
        _ initializerContainsClosure: Bool
    ) -> StmtID {
        let loop = ForStatement(
            initializer: initializer,
            condition: condition,
            increment: iter,
            statement: statements,
            lexicalVariables: adoptEnvironment(&facade, lexicalVariables),
            initializerContainsClosure: initializerContainsClosure
        )
        return makeStatement(.for(loop), location, startOffset: Self.startOffset(location))
    }

    private mutating func enumeration(
        _ facade: inout JSC.JSParseFacade,
        _ lexpr: ExprID,
        _ iter: ExprID,
        _ statements: StmtID,
        _ start: JSC.JSTextPosition,
        _ divot: JSC.JSTextPosition,
        _ end: JSC.JSTextPosition,
        _ lexicalVariables: JSC.JSParseEnvironment
    ) -> EnumerationStatement {
        EnumerationStatement(
            lexpr: lexpr,
            expr: iter,
            statement: statements,
            lexicalVariables: adoptEnvironment(&facade, lexicalVariables),
            exceptionData: ASTBuilder.exceptionData(divot: divot, divotStart: start, divotEnd: end)
        )
    }

    mutating func createForInLoop(
        _ facade: inout JSC.JSParseFacade,
        _ location: JSC.JSTokenLocation,
        _ lhs: ExprID,
        _ iter: ExprID,
        _ statements: StmtID,
        _ eStart: JSC.JSTextPosition,
        _ eDivot: JSC.JSTextPosition,
        _ eEnd: JSC.JSTextPosition,
        _ lexicalVariables: JSC.JSParseEnvironment
    ) -> StmtID {
        let loop = enumeration(&facade, lhs, iter, statements, eStart, eDivot, eEnd, lexicalVariables)
        return makeStatement(.forIn(loop), location, startOffset: Self.startOffset(location))
    }

    mutating func createForInLoop(
        _ facade: inout JSC.JSParseFacade,
        _ location: JSC.JSTokenLocation,
        pattern: PatternID,
        _ iter: ExprID,
        _ statements: StmtID,
        _ declLocation: JSC.JSTokenLocation,
        _ eStart: JSC.JSTextPosition,
        _ eDivot: JSC.JSTextPosition,
        _ eEnd: JSC.JSTextPosition,
        _ lexicalVariables: JSC.JSParseEnvironment
    ) -> StmtID {
        let lexpr = arena.make(
            .destructuringAssignment,
            ExpressionNode(declLocation, .destructuringAssignment(DestructuringAssignmentNode(bindings: pattern, initializer: nil)))
        )
        return createForInLoop(
            &facade,
            location,
            lexpr,
            iter,
            statements,
            eStart,
            eDivot,
            eEnd,
            lexicalVariables
        )
    }

    mutating func createForOfLoop(
        _ facade: inout JSC.JSParseFacade,
        isForAwait: Bool,
        _ location: JSC.JSTokenLocation,
        _ lhs: ExprID,
        _ iter: ExprID,
        _ statements: StmtID,
        _ eStart: JSC.JSTextPosition,
        _ eDivot: JSC.JSTextPosition,
        _ eEnd: JSC.JSTextPosition,
        _ lexicalVariables: JSC.JSParseEnvironment
    ) -> StmtID {
        let loop = enumeration(&facade, lhs, iter, statements, eStart, eDivot, eEnd, lexicalVariables)
        let statement = makeStatement(
            .forOf(loop, isForAwait: isForAwait),
            location,
            startOffset: Self.startOffset(location)
        )
        if isForAwait {
            usesAwait()
        }
        return statement
    }

    mutating func createForOfLoop(
        _ facade: inout JSC.JSParseFacade,
        isForAwait: Bool,
        _ location: JSC.JSTokenLocation,
        pattern: PatternID,
        _ iter: ExprID,
        _ statements: StmtID,
        _ declLocation: JSC.JSTokenLocation,
        _ eStart: JSC.JSTextPosition,
        _ eDivot: JSC.JSTextPosition,
        _ eEnd: JSC.JSTextPosition,
        _ lexicalVariables: JSC.JSParseEnvironment
    ) -> StmtID {
        let lexpr = arena.make(
            .destructuringAssignment,
            ExpressionNode(declLocation, .destructuringAssignment(DestructuringAssignmentNode(bindings: pattern, initializer: nil)))
        )
        return createForOfLoop(
            &facade,
            isForAwait: isForAwait,
            location,
            lexpr,
            iter,
            statements,
            eStart,
            eDivot,
            eEnd,
            lexicalVariables
        )
    }

    mutating func createReturnStatement(
        _ location: JSC.JSTokenLocation,
        _ expression: ExprID?,
        _ start: JSC.JSTextPosition,
        _ end: JSC.JSTextPosition
    ) -> StmtID {
        makeStatement(
            .return(
                ReturnStatement(value: expression, exceptionData: ASTBuilder.exceptionData(divot: end, divotStart: start, divotEnd: end))
            ),
            location,
            startOffset: start.offset
        )
    }

    mutating func createBreakStatement(
        _ location: JSC.JSTokenLocation,
        _ ident: JSC.JSParseIdentifier,
        _ start: JSC.JSTextPosition,
        _ end: JSC.JSTextPosition
    ) -> StmtID {
        makeStatement(
            .break(JumpStatement(identifier: ident, exceptionData: ASTBuilder.exceptionData(divot: end, divotStart: start, divotEnd: end))),
            location,
            startOffset: start.offset
        )
    }

    mutating func createContinueStatement(
        _ location: JSC.JSTokenLocation,
        _ ident: JSC.JSParseIdentifier,
        _ start: JSC.JSTextPosition,
        _ end: JSC.JSTextPosition
    ) -> StmtID {
        makeStatement(
            .continue(
                JumpStatement(identifier: ident, exceptionData: ASTBuilder.exceptionData(divot: end, divotStart: start, divotEnd: end))
            ),
            location,
            startOffset: start.offset
        )
    }

    mutating func createTryStatement(
        _ facade: inout JSC.JSParseFacade,
        _ location: JSC.JSTokenLocation,
        _ tryBlock: StmtID,
        _ catchPattern: PatternID?,
        _ catchBlock: StmtID?,
        _ finallyBlock: StmtID?,
        _ catchEnvironment: JSC.JSParseEnvironment
    ) -> StmtID {
        let statement = TryStatement(
            tryBlock: tryBlock,
            catchPattern: catchPattern,
            catchBlock: catchBlock,
            finallyBlock: finallyBlock,
            catchEnvironment: adoptEnvironment(&facade, catchEnvironment)
        )
        return makeStatement(.try(statement), location, startOffset: Self.startOffset(location))
    }

    mutating func createSwitchStatement(
        _ facade: inout JSC.JSParseFacade,
        _ location: JSC.JSTokenLocation,
        _ expr: ExprID,
        _ firstClauses: CaseClauseID?,
        _ defaultClause: CaseClauseID?,
        _ secondClauses: CaseClauseID?,
        _ lexicalVariables: JSC.JSParseEnvironment,
        _ functionStack: JSC.JSParseFunctionStack
    ) -> StmtID {
        // The switch's case block is these three links: the clauses before the default, the default, the clauses after.
        let statement = SwitchStatement(
            expr: expr,
            firstClauses: firstClauses,
            defaultClause: defaultClause,
            secondClauses: secondClauses,
            lexicalVariables: adoptEnvironment(&facade, lexicalVariables),
            functionStack: adoptFunctionStack(&facade, functionStack)
        )
        return makeStatement(.switch(statement), location, startOffset: Self.startOffset(location))
    }

    mutating func createWhileStatement(
        _ location: JSC.JSTokenLocation,
        _ expr: ExprID,
        _ statement: StmtID
    ) -> StmtID {
        makeStatement(
            .while(WhileStatement(condition: expr, statement: statement)),
            location,
            startOffset: Self.startOffset(location)
        )
    }

    mutating func createDoWhileStatement(
        _ location: JSC.JSTokenLocation,
        _ statement: StmtID,
        _ expr: ExprID
    ) -> StmtID {
        makeStatement(
            .doWhile(DoWhileStatement(statement: statement, condition: expr)),
            location,
            startOffset: Self.startOffset(location)
        )
    }

    mutating func createLabelStatement(
        _ location: JSC.JSTokenLocation,
        _ ident: JSC.JSParseIdentifier,
        _ statement: StmtID,
        _ start: JSC.JSTextPosition,
        _ end: JSC.JSTextPosition
    ) -> StmtID {
        makeStatement(
            .label(
                LabelStatement(
                    name: ident,
                    statement: statement,
                    exceptionData: ASTBuilder.exceptionData(divot: end, divotStart: start, divotEnd: end)
                )
            ),
            location
        )
    }

    mutating func createWithStatement(
        _ location: JSC.JSTokenLocation,
        _ expr: ExprID,
        _ statement: StmtID,
        _ start: UInt32,
        _ end: JSC.JSTextPosition
    ) -> StmtID {
        usesWith()
        let with = WithStatement(
            expr: expr,
            statement: statement,
            divot: end,
            expressionLength: UInt32(bitPattern: end.offset) &- start
        )
        return makeStatement(.with(with), location, startOffset: Self.startOffset(location))
    }

    mutating func createThrowStatement(
        _ location: JSC.JSTokenLocation,
        _ expr: ExprID,
        _ start: JSC.JSTextPosition,
        _ end: JSC.JSTextPosition
    ) -> StmtID {
        makeStatement(
            .throw(ThrowStatement(expr: expr, exceptionData: ASTBuilder.exceptionData(divot: end, divotStart: start, divotEnd: end))),
            location,
            startOffset: start.offset
        )
    }

    mutating func createDebugger(_ location: JSC.JSTokenLocation) -> StmtID {
        makeStatement(.debugger, location, startOffset: Self.startOffset(location))
    }

    func shouldSkipPauseLocation(_ statement: StmtID?) -> Bool {
        guard let statement else { return true }
        if case .label = arena[statement].kind { return true }
        return false
    }

    /// `Node::setEndOffset`, `setStartOffset` and `breakpointLocation` on a statement.
    @inline(always)
    mutating func setEndOffset(_ statement: StmtID, _ offset: Int32) {
        arena.modify(statement) { $0.header.endOffset = offset }
    }

    func endOffset(_ statement: StmtID) -> Int32 {
        arena[statement].header.endOffset
    }

    mutating func setStartOffset(_ statement: StmtID, _ offset: Int32) {
        arena.modify(statement) { $0.header.startOffset = offset }
    }

    @inline(always)
    mutating func breakpointLocation(_ statement: StmtID) -> JSC.JSTextPosition {
        arena.modify(statement) { $0.header.setNeedsDebugHook() }
        return arena[statement].header.position
    }

    // MARK: Switch clauses

    mutating func createClause(_ expr: ExprID?, _ statements: SourceElementsID) -> CaseClauseID {
        arena.makeCaseClause(expr: expr, statements: statements)
    }

    /// A ClauseListNode is its clause here: the list is the chain of `next` links, which the first clause heads.
    mutating func createClauseList(_ clause: CaseClauseID) -> CaseClauseID {
        clause
    }

    mutating func createClauseList(_ tail: CaseClauseID, _ clause: CaseClauseID) -> CaseClauseID {
        var list = CaseClauseList(head: tail, tail: tail)
        arena.append(clause, to: &list)
        return clause
    }

    mutating func setStartOffset(_ clause: CaseClauseID, _ offset: Int32) {
        arena.setStartOffset(offset, of: clause)
    }
}

// MARK: Scope bookkeeping

extension ASTBuilder {
    /// Moves a scope's variable environment from the facade's table to the parsed root's, where the generator
    /// reads it.
    ///
    /// The null handle is the empty environment of a node that takes none.
    private mutating func adoptEnvironment(
        _ facade: inout JSC.JSParseFacade,
        _ handle: JSC.JSParseEnvironment
    ) -> VariableEnvironmentHandle {
        VariableEnvironmentHandle(index: handle.index == 0 ? 0 : facade.adoptEnvironment(handle))
    }

    /// The same for the function declarations hoisted to a scope: the metadata handles become one run.
    private mutating func adoptFunctionStack(
        _ facade: inout JSC.JSParseFacade,
        _ handle: JSC.JSParseFunctionStack
    ) -> FunctionStackRange {
        guard handle.index != 0 else { return FunctionStackRange() }
        return arena.makeFunctionStack(count: facade.functionStackCount(handle)) {
            FunctionMetadataHandle(index: facade.adoptFunctionStackEntry(handle, $0))
        }
    }
}

// MARK: Functions

extension ASTBuilder {
    /// A function's name, body, length and source range, as the parser gives them.
    struct FunctionParts {
        var name: JSC.JSParseIdentifier
        var body: FunctionMetadataHandle
        var parameterCount: UInt32
        var functionLength: UInt32
        var startOffset: UInt32
        var endOffset: UInt32
    }

    mutating func makeFunctionMetadata(
        _ facade: inout JSC.JSParseFacade,
        _ startLocation: JSC.JSTokenLocation,
        _ endLocation: JSC.JSTokenLocation,
        _ functionStart: UInt32,
        _ functionNameStart: Int32,
        _ parametersStart: Int32,
        _ implementationVisibility: JSC.ImplementationVisibility,
        _ lexicallyScopedFeatures: JSC.LexicallyScopedFeatures,
        _ constructorKind: JSC.ConstructorKind,
        _ superBinding: JSC.SuperBinding,
        _ parameterCount: UInt32,
        _ mode: JSC.SourceParseMode,
        _ isArrowFunctionBodyExpression: Bool
    ) -> FunctionMetadataHandle {
        FunctionMetadataHandle(
            index: facade.createRootFunctionMetadata(
                startLocation,
                endLocation,
                functionStart,
                functionNameStart,
                parametersStart,
                implementationVisibility,
                lexicallyScopedFeatures,
                constructorKind,
                superBinding,
                parameterCount,
                mode,
                isArrowFunctionBodyExpression
            )
        )
    }

    /// `FunctionMetadataNode::finishParsing` with `SourceCode::subExpression(start, end)`, which a function's
    /// declaration, expression, arrow function and method definition nodes all do when they are made.
    private mutating func finishParsing(
        _ facade: inout JSC.JSParseFacade,
        _ function: FunctionParts,
        closeBrace: UInt32,
        name: JSC.JSParseIdentifier,
        _ mode: JSC.FunctionMode,
        startingAt location: JSC.JSTokenLocation
    ) {
        facade.finishParsingFunctionMetadata(
            function.body.index,
            function.startOffset,
            closeBrace,
            name,
            mode,
            Int32(bitPattern: location.startOffset)
        )
    }

    mutating func createFuncDeclStatement(
        _ facade: inout JSC.JSParseFacade,
        _ location: JSC.JSTokenLocation,
        _ function: FunctionParts
    ) -> StmtID {
        finishParsing(&facade, function, closeBrace: function.endOffset, name: function.name, .FunctionDeclaration, startingAt: location)
        if facade.identifierIsArguments(function.name) {
            usesArguments()
        }
        return arena.makeStatement(.functionDeclaration(function.body), at: location)
    }
}

// MARK: Parameters

extension ASTBuilder {
    mutating func createFormalParameterList() -> Int {
        scratch.parameterLists.append(FunctionParameters())
        return scratch.parameterLists.count - 1
    }

    mutating func appendParameter(
        _ facade: inout JSC.JSParseFacade,
        _ list: Int,
        _ pattern: PatternID,
        _ defaultValue: ExprID?
    ) {
        arena.append(pattern, defaultValue: defaultValue, to: &scratch.parameterLists[list])
        tryInferNameInPattern(&facade, pattern, defaultValue)
    }

    mutating func createRestParameter(_ pattern: PatternID, numParametersToSkip: Int) -> PatternID {
        arena.makeRestParameter(pattern, numParametersToSkip: UInt32(numParametersToSkip))
    }

    /// The parameters of a function body, laid out in order for the generator to index (`FunctionParameters` of the
    /// C++ is a list the body's scope node holds).
    mutating func finishParameters(_ list: Int?) -> ParameterRange? {
        guard let list else { return nil }
        return arena.finish(scratch.parameterLists[list])
    }
}

// MARK: Classes and fields

extension ASTBuilder {
    mutating func createClassDeclStatement(
        _ facade: inout JSC.JSParseFacade,
        _ location: JSC.JSTokenLocation,
        _ classExpression: ExprID,
        _ classStart: JSC.JSTextPosition,
        _ classEnd: JSC.JSTextPosition
    ) -> StmtID {
        guard case .classExpr(let classID) = arena[classExpression].kind else {
            preconditionFailure("a class declaration holds a class expression")
        }
        let className = arena[classID].name
        let assign = expression(
            createAssignResolve(
                &facade,
                location,
                className,
                .expression(classExpression),
                classStart,
                JSC.JSTextPosition(classStart.offset + 1),
                classEnd,
                .DeclarationStatement
            )
        )
        return makeStatement(.classDeclaration(assign), location, startOffset: Self.startOffset(location))
    }
}

// MARK: Patterns

extension ASTBuilder {
    mutating func createArrayPattern() -> PatternID {
        arena.makeArrayPattern()
    }

    mutating func appendArrayPatternSkipEntry(_ node: PatternID) {
        arena.appendIndex(to: node, .elision, pattern: nil, defaultValue: nil)
    }

    mutating func appendArrayPatternEntry(
        _ facade: inout JSC.JSParseFacade,
        _ node: PatternID,
        _ pattern: PatternID,
        _ defaultValue: ExprID?
    ) {
        arena.appendIndex(to: node, .element, pattern: pattern, defaultValue: defaultValue)
        tryInferNameInPattern(&facade, pattern, defaultValue)
    }

    mutating func appendArrayPatternRestEntry(_ node: PatternID, _ pattern: PatternID) {
        arena.appendIndex(to: node, .restElement, pattern: pattern, defaultValue: nil)
    }

    mutating func finishArrayPattern(
        _ node: PatternID,
        _ divotStart: JSC.JSTextPosition,
        _ divot: JSC.JSTextPosition,
        _ divotEnd: JSC.JSTextPosition
    ) {
        arena.setExceptionSourceCode(of: node, divot: divot, divotStart: divotStart, divotEnd: divotEnd)
    }

    mutating func createObjectPattern() -> PatternID {
        arena.makeObjectPattern()
    }

    mutating func appendObjectPatternEntry(
        _ facade: inout JSC.JSParseFacade,
        _ node: PatternID,
        wasString: Bool,
        _ identifier: JSC.JSParseIdentifier,
        _ pattern: PatternID,
        _ defaultValue: ExprID?
    ) {
        arena.appendEntry(
            to: node,
            propertyName: identifier,
            propertyExpression: nil,
            wasString: wasString,
            pattern: pattern,
            defaultValue: defaultValue,
            bindingType: .element
        )
        tryInferNameInPattern(&facade, pattern, defaultValue)
    }

    mutating func appendObjectPatternEntry(
        _ facade: inout JSC.JSParseFacade,
        _ node: PatternID,
        propertyExpression: ExprID,
        _ pattern: PatternID,
        _ defaultValue: ExprID?
    ) {
        arena.appendEntry(
            to: node,
            propertyName: JSC.JSParseIdentifier(),
            propertyExpression: propertyExpression,
            wasString: false,
            pattern: pattern,
            defaultValue: defaultValue,
            bindingType: .element
        )
        tryInferNameInPattern(&facade, pattern, defaultValue)
    }

    mutating func appendObjectPatternRestEntry(_ node: PatternID, _ pattern: PatternID) {
        arena.appendEntry(
            to: node,
            propertyName: JSC.JSParseIdentifier(),
            propertyExpression: nil,
            wasString: false,
            pattern: pattern,
            defaultValue: nil,
            bindingType: .restElement
        )
    }

    mutating func setContainsObjectRestElement(_ node: PatternID, _ containsRestElement: Bool) {
        arena.setContainsRestElement(containsRestElement, of: node)
    }

    mutating func setContainsComputedProperty(_ node: PatternID, _ containsComputedProperty: Bool) {
        arena.setContainsComputedProperty(containsComputedProperty, of: node)
    }

    mutating func finishObjectPattern(
        _ node: PatternID,
        _ divotStart: JSC.JSTextPosition,
        _ divot: JSC.JSTextPosition,
        _ divotEnd: JSC.JSTextPosition
    ) {
        arena.setExceptionSourceCode(of: node, divot: divot, divotStart: divotStart, divotEnd: divotEnd)
    }

    mutating func createBindingLocation(
        _ location: JSC.JSTokenLocation,
        _ boundProperty: JSC.JSParseIdentifier,
        _ start: JSC.JSTextPosition,
        _ end: JSC.JSTextPosition,
        _ context: AssignmentContext
    ) -> PatternID {
        if context == .awaitUsingDeclarationStatement {
            usesAwait()
        }
        return arena.makeBindingPattern(boundProperty, start: start, end: end, context: context)
    }

    mutating func createAssignmentElement(
        _ facade: inout JSC.JSParseFacade,
        _ assignmentTarget: ExprID,
        _ start: JSC.JSTextPosition,
        _ end: JSC.JSTextPosition
    ) -> PatternID {
        checkArgumentsLengthModification(&facade, assignmentTarget)
        return arena.makeAssignmentElement(assignmentTarget, start: start, end: end)
    }

    func isBindingNode(_ pattern: PatternID) -> Bool {
        arena[pattern].isBindingNode
    }

    /// ASTBuilder::tryInferNameInPattern: a default value of a binding, or of a parenthesis-free identifier target,
    /// that is an anonymous function or class takes the binding's name.
    private mutating func tryInferNameInPattern(
        _ facade: inout JSC.JSParseFacade,
        _ pattern: PatternID,
        _ defaultValue: ExprID?
    ) {
        guard let defaultValue else { return }
        switch arena[pattern].kind {
        case .binding(let binding):
            inferName(&facade, binding.boundProperty, for: defaultValue)
        case .assignmentElement(let element):
            let target = arena[element.assignmentTarget]
            if case .resolve(let resolve) = target.kind, !target.isParenthesized {
                inferName(&facade, resolve.identifier, for: defaultValue)
            }
        case .array, .object, .rest:
            break
        }
    }
}

// MARK: Module items

extension ASTBuilder {
    mutating func createModuleName(
        _ location: JSC.JSTokenLocation,
        _ moduleName: JSC.JSParseIdentifier
    )
        -> ModuleItemID
    {
        arena.make(ModuleItemNode(header: NodeHeader(location: location), kind: .moduleName(moduleName)))
    }

    mutating func createImportSpecifier(
        _ location: JSC.JSTokenLocation,
        _ importedName: JSC.JSParseIdentifier,
        _ localName: JSC.JSParseIdentifier
    ) -> ModuleItemID {
        arena.make(
            ModuleItemNode(
                header: NodeHeader(location: location),
                kind: .importSpecifier(importedName: importedName, localName: localName)
            )
        )
    }

    mutating func createExportSpecifier(
        _ location: JSC.JSTokenLocation,
        _ localName: JSC.JSParseIdentifier,
        _ exportedName: JSC.JSParseIdentifier
    ) -> ModuleItemID {
        arena.make(
            ModuleItemNode(
                header: NodeHeader(location: location),
                kind: .exportSpecifier(localName: localName, exportedName: exportedName)
            )
        )
    }

    /// An import specifier list, an import attributes list or an export specifier list, which the parser extends.
    mutating func createModuleItemList() -> Int {
        scratch.moduleItemLists.append(ModuleItemList())
        return scratch.moduleItemLists.count - 1
    }

    mutating func appendModuleItem(_ list: Int, _ item: ModuleItemID) {
        arena.append(item, to: &scratch.moduleItemLists[list])
    }

    mutating func appendImportAttribute(
        _ list: Int,
        _ key: JSC.JSParseIdentifier,
        _ value: JSC.JSParseIdentifier
    ) {
        let item = arena.make(
            ModuleItemNode(
                header: NodeHeader(location: JSC.JSTokenLocation()),
                kind: .importAttribute(key: key, value: value)
            )
        )
        arena.append(item, to: &scratch.moduleItemLists[list])
    }

    mutating func createImportDeclaration(
        _ location: JSC.JSTokenLocation,
        _ type: ImportType,
        _ importSpecifierList: Int,
        _ moduleName: ModuleItemID,
        _ importAttributesList: Int?
    ) -> StmtID {
        let declaration = ImportDeclaration(
            type: type,
            specifiers: scratch.moduleItemLists[importSpecifierList],
            moduleName: moduleName,
            attributes: importAttributesList.map { scratch.moduleItemLists[$0] } ?? ModuleItemList()
        )
        return arena.makeStatement(.importDeclaration(declaration), at: location)
    }

    mutating func createExportAllDeclaration(
        _ location: JSC.JSTokenLocation,
        _ moduleName: ModuleItemID,
        _ importAttributesList: Int?
    ) -> StmtID {
        let declaration = ExportAllDeclaration(
            moduleName: moduleName,
            attributes: importAttributesList.map { scratch.moduleItemLists[$0] } ?? ModuleItemList()
        )
        return arena.makeStatement(.exportAllDeclaration(declaration), at: location)
    }

    mutating func createExportDefaultDeclaration(
        _ location: JSC.JSTokenLocation,
        _ declaration: StmtID,
        _ localName: JSC.JSParseIdentifier
    ) -> StmtID {
        arena.makeStatement(
            .exportDefaultDeclaration(ExportDefaultDeclaration(declaration: declaration, localName: localName)),
            at: location
        )
    }

    mutating func createExportLocalDeclaration(_ location: JSC.JSTokenLocation, _ declaration: StmtID) -> StmtID {
        arena.makeStatement(.exportLocalDeclaration(declaration), at: location)
    }

    mutating func createExportNamedDeclaration(
        _ location: JSC.JSTokenLocation,
        _ exportSpecifierList: Int,
        _ moduleName: ModuleItemID?,
        _ importAttributesList: Int?
    ) -> StmtID {
        let declaration = ExportNamedDeclaration(
            specifiers: scratch.moduleItemLists[exportSpecifierList],
            moduleName: moduleName,
            attributes: importAttributesList.map { scratch.moduleItemLists[$0] } ?? ModuleItemList()
        )
        return arena.makeStatement(.exportNamedDeclaration(declaration), at: location)
    }
}

// MARK: The TreeBuilder surface

// What the parser calls: each member unwraps the handles it takes, which the grammar guarantees to be of the family
// the member names (the checks are the `Node` accessors'), and wraps its result.

extension ASTBuilder.Node {
    fileprivate var statement: StmtID {
        guard case .statement(let id) = self else { preconditionFailure("not a statement") }
        return id
    }
    fileprivate var statementOrNil: StmtID? {
        if case .none = self { return nil }
        return statement
    }
    fileprivate var expressionOrNil: ExprID? {
        if case .none = self { return nil }
        return expression
    }
    fileprivate var pattern: PatternID {
        guard case .pattern(let id) = self else { preconditionFailure("not a pattern") }
        return id
    }
    fileprivate var patternOrNil: PatternID? {
        if case .none = self { return nil }
        return pattern
    }
    fileprivate var sourceElements: SourceElementsID {
        guard case .sourceElements(let id) = self else { preconditionFailure("not source elements") }
        return id
    }
    fileprivate var sourceElementsOrNil: SourceElementsID? {
        if case .none = self { return nil }
        return sourceElements
    }
    fileprivate var caseClause: CaseClauseID {
        guard case .clause(let id) = self else { preconditionFailure("not a case clause") }
        return id
    }
    fileprivate var caseClauseOrNil: CaseClauseID? {
        if case .none = self { return nil }
        return caseClause
    }
    fileprivate var moduleItem: ModuleItemID {
        guard case .moduleItem(let id) = self else { preconditionFailure("not a module item") }
        return id
    }
    fileprivate var moduleItemOrNil: ModuleItemID? {
        if case .none = self { return nil }
        return moduleItem
    }
    fileprivate var function: FunctionMetadataHandle {
        guard case .functionMetadata(let handle) = self else { preconditionFailure("not a function body") }
        return handle
    }
    fileprivate var parameterList: Int {
        guard case .parameters(let index) = self else { preconditionFailure("not a parameter list") }
        return index
    }
    fileprivate var moduleItemList: Int {
        guard case .moduleItemList(let index) = self else { preconditionFailure("not a module item list") }
        return index
    }
    /// An import attributes list, which the parser passes as the null node for a declaration without a `with`
    /// clause; C++ takes a null pointer there, which the module analyzer reads as an empty list.
    fileprivate var moduleItemListOrNil: Int? {
        if case .none = self { return nil }
        return moduleItemList
    }
}

extension ASTBuilder.FunctionParts {
    fileprivate init(_ info: FunctionInfo<ASTBuilder>) {
        self.init(
            name: info.name,
            body: info.body.function,
            parameterCount: info.parameterCount,
            functionLength: info.functionLength,
            startOffset: info.startOffset,
            endOffset: info.endOffset
        )
    }
}

extension ASTBuilder {
    typealias Expression = Node

    mutating func createSourceElements(_ facade: inout JSC.JSParseFacade) -> Node {
        .sourceElements(createSourceElements())
    }

    mutating func appendStatement(_ facade: inout JSC.JSParseFacade, _ elements: Node, _ statement: Node) {
        appendStatement(elements.sourceElements, statement.statement)
    }
    mutating func createEmptyStatement(_ facade: inout JSC.JSParseFacade, _ location: JSC.JSTokenLocation) -> Node {
        .statement(createEmptyStatement(location))
    }
    mutating func createDeclarationStatement(
        _ facade: inout JSC.JSParseFacade,
        _ location: JSC.JSTokenLocation,
        _ expr: Node
    ) -> Node {
        .statement(createDeclarationStatement(location, expression(expr)))
    }
    mutating func createExprStatement(
        _ facade: inout JSC.JSParseFacade,
        _ location: JSC.JSTokenLocation,
        _ expr: Node,
        _ start: JSC.JSTextPosition
    ) -> Node {
        .statement(createExprStatement(location, expression(expr), start))
    }
    mutating func createBlockStatement(
        _ facade: inout JSC.JSParseFacade,
        _ location: JSC.JSTokenLocation,
        _ elements: Node,
        _ lexicalVariables: JSC.JSParseEnvironment,
        _ functionStack: JSC.JSParseFunctionStack
    ) -> Node {
        .statement(
            createBlockStatement(&facade, location, elements.sourceElementsOrNil, lexicalVariables, functionStack)
        )
    }
    mutating func createIfStatement(
        _ facade: inout JSC.JSParseFacade,
        _ location: JSC.JSTokenLocation,
        _ condition: Node,
        _ trueBlock: Node,
        _ falseBlock: Node
    ) -> Node {
        .statement(createIfStatement(location, expression(condition), trueBlock.statement, falseBlock.statementOrNil))
    }
    mutating func createForLoop(
        _ facade: inout JSC.JSParseFacade,
        _ location: JSC.JSTokenLocation,
        _ initializer: Node,
        _ condition: Node,
        _ iter: Node,
        _ statements: Node,
        _ lexicalVariables: JSC.JSParseEnvironment,
        _ initializerContainsClosure: Bool
    ) -> Node {
        .statement(
            createForLoop(
                &facade,
                location,
                initializer.expressionOrNil,
                condition.expressionOrNil,
                iter.expressionOrNil,
                statements.statement,
                lexicalVariables,
                initializerContainsClosure
            )
        )
    }
    mutating func createForInLoop(
        _ facade: inout JSC.JSParseFacade,
        _ location: JSC.JSTokenLocation,
        _ lhs: Node,
        _ iter: Node,
        _ statements: Node,
        _ endLocation: JSC.JSTokenLocation,
        _ eStart: JSC.JSTextPosition,
        _ eDivot: JSC.JSTextPosition,
        _ eEnd: JSC.JSTextPosition,
        _ lexicalVariables: JSC.JSParseEnvironment
    ) -> Node {
        .statement(
            createForInLoop(
                &facade,
                location,
                expression(lhs),
                expression(iter),
                statements.statement,
                eStart,
                eDivot,
                eEnd,
                lexicalVariables
            )
        )
    }
    mutating func createForInLoopWithDestructuringPattern(
        _ facade: inout JSC.JSParseFacade,
        _ location: JSC.JSTokenLocation,
        _ pattern: Node,
        _ iter: Node,
        _ statements: Node,
        _ declLocation: JSC.JSTokenLocation,
        _ eStart: JSC.JSTextPosition,
        _ eDivot: JSC.JSTextPosition,
        _ eEnd: JSC.JSTextPosition,
        _ lexicalVariables: JSC.JSParseEnvironment
    ) -> Node {
        .statement(
            createForInLoop(
                &facade,
                location,
                pattern: pattern.pattern,
                expression(iter),
                statements.statement,
                declLocation,
                eStart,
                eDivot,
                eEnd,
                lexicalVariables
            )
        )
    }
    mutating func createForOfLoop(
        _ facade: inout JSC.JSParseFacade,
        _ isForAwait: Bool,
        _ location: JSC.JSTokenLocation,
        _ lhs: Node,
        _ iter: Node,
        _ statements: Node,
        _ endLocation: JSC.JSTokenLocation,
        _ eStart: JSC.JSTextPosition,
        _ eDivot: JSC.JSTextPosition,
        _ eEnd: JSC.JSTextPosition,
        _ lexicalVariables: JSC.JSParseEnvironment
    ) -> Node {
        .statement(
            createForOfLoop(
                &facade,
                isForAwait: isForAwait,
                location,
                expression(lhs),
                expression(iter),
                statements.statement,
                eStart,
                eDivot,
                eEnd,
                lexicalVariables
            )
        )
    }
    mutating func createForOfLoopWithDestructuringPattern(
        _ facade: inout JSC.JSParseFacade,
        _ isForAwait: Bool,
        _ location: JSC.JSTokenLocation,
        _ pattern: Node,
        _ iter: Node,
        _ statements: Node,
        _ declLocation: JSC.JSTokenLocation,
        _ eStart: JSC.JSTextPosition,
        _ eDivot: JSC.JSTextPosition,
        _ eEnd: JSC.JSTextPosition,
        _ lexicalVariables: JSC.JSParseEnvironment
    ) -> Node {
        .statement(
            createForOfLoop(
                &facade,
                isForAwait: isForAwait,
                location,
                pattern: pattern.pattern,
                expression(iter),
                statements.statement,
                declLocation,
                eStart,
                eDivot,
                eEnd,
                lexicalVariables
            )
        )
    }
    mutating func createReturnStatement(
        _ facade: inout JSC.JSParseFacade,
        _ location: JSC.JSTokenLocation,
        _ expression: Node,
        _ start: JSC.JSTextPosition,
        _ end: JSC.JSTextPosition
    ) -> Node {
        .statement(createReturnStatement(location, expression.expressionOrNil, start, end))
    }
    mutating func createBreakStatement(
        _ facade: inout JSC.JSParseFacade,
        _ location: JSC.JSTokenLocation,
        _ ident: JSC.JSParseIdentifier,
        _ start: JSC.JSTextPosition,
        _ end: JSC.JSTextPosition
    ) -> Node {
        .statement(createBreakStatement(location, ident, start, end))
    }
    mutating func createContinueStatement(
        _ facade: inout JSC.JSParseFacade,
        _ location: JSC.JSTokenLocation,
        _ ident: JSC.JSParseIdentifier,
        _ start: JSC.JSTextPosition,
        _ end: JSC.JSTextPosition
    ) -> Node {
        .statement(createContinueStatement(location, ident, start, end))
    }
    mutating func createTryStatement(
        _ facade: inout JSC.JSParseFacade,
        _ location: JSC.JSTokenLocation,
        _ tryBlock: Node,
        _ catchPattern: Node,
        _ catchBlock: Node,
        _ finallyBlock: Node,
        _ catchEnvironment: JSC.JSParseEnvironment
    ) -> Node {
        .statement(
            createTryStatement(
                &facade,
                location,
                tryBlock.statement,
                catchPattern.patternOrNil,
                catchBlock.statementOrNil,
                finallyBlock.statementOrNil,
                catchEnvironment
            )
        )
    }
    mutating func createSwitchStatement(
        _ facade: inout JSC.JSParseFacade,
        _ location: JSC.JSTokenLocation,
        _ expr: Node,
        _ firstClauses: Node,
        _ defaultClause: Node,
        _ secondClauses: Node,
        _ lexicalVariables: JSC.JSParseEnvironment,
        _ functionStack: JSC.JSParseFunctionStack
    ) -> Node {
        .statement(
            createSwitchStatement(
                &facade,
                location,
                expression(expr),
                firstClauses.caseClauseOrNil,
                defaultClause.caseClauseOrNil,
                secondClauses.caseClauseOrNil,
                lexicalVariables,
                functionStack
            )
        )
    }
    mutating func createWhileStatement(
        _ facade: inout JSC.JSParseFacade,
        _ location: JSC.JSTokenLocation,
        _ expr: Node,
        _ statement: Node
    ) -> Node {
        .statement(createWhileStatement(location, expression(expr), statement.statement))
    }
    mutating func createDoWhileStatement(
        _ facade: inout JSC.JSParseFacade,
        _ location: JSC.JSTokenLocation,
        _ statement: Node,
        _ expr: Node
    ) -> Node {
        .statement(createDoWhileStatement(location, statement.statement, expression(expr)))
    }
    mutating func createLabelStatement(
        _ facade: inout JSC.JSParseFacade,
        _ location: JSC.JSTokenLocation,
        _ ident: JSC.JSParseIdentifier,
        _ statement: Node,
        _ start: JSC.JSTextPosition,
        _ end: JSC.JSTextPosition
    ) -> Node {
        .statement(createLabelStatement(location, ident, statement.statement, start, end))
    }
    mutating func createWithStatement(
        _ facade: inout JSC.JSParseFacade,
        _ location: JSC.JSTokenLocation,
        _ expr: Node,
        _ statement: Node,
        _ start: UInt32,
        _ end: JSC.JSTextPosition
    ) -> Node {
        .statement(createWithStatement(location, expression(expr), statement.statement, start, end))
    }
    mutating func createThrowStatement(
        _ facade: inout JSC.JSParseFacade,
        _ location: JSC.JSTokenLocation,
        _ expr: Node,
        _ start: JSC.JSTextPosition,
        _ end: JSC.JSTextPosition
    ) -> Node {
        .statement(createThrowStatement(location, expression(expr), start, end))
    }
    mutating func createDebugger(_ facade: inout JSC.JSParseFacade, _ location: JSC.JSTokenLocation) -> Node {
        .statement(createDebugger(location))
    }
    func shouldSkipPauseLocation(_ facade: inout JSC.JSParseFacade, _ statement: Node) -> Bool {
        shouldSkipPauseLocation(statement.statementOrNil)
    }
    /// `Node::setNeedsDebugHook` and `position` on a statement or an expression (`ASTBuilder::breakpointLocation`).
    @inline(always)
    mutating func breakpointLocation(_ facade: inout JSC.JSParseFacade, _ node: Node) -> JSC.JSTextPosition {
        if case .expression(let expression) = node {
            arena.modify(expression) { $0.setNeedsDebugHook() }
            return arena[expression].position
        }
        return breakpointLocation(node.statement)
    }
    /// `Node::setEndOffset` on what the grammar passes: a statement, an expression or a function body (the
    /// FunctionMetadataNode, which the parsed root's storage holds).
    @inline(always)
    mutating func setEndOffset(_ facade: inout JSC.JSParseFacade, _ node: Node, _ offset: Int32) {
        switch node {
        case .expression(let expression):
            arena.modify(expression) { $0.endOffset = offset }
        case .functionMetadata(let metadata):
            facade.setFunctionMetadataEndOffset(metadata.index, offset)
        default:
            setEndOffset(node.statement, offset)
        }
    }
    func endOffset(_ facade: inout JSC.JSParseFacade, _ node: Node) -> Int32 {
        switch node {
        case .expression(let expression):
            arena[expression].endOffset
        case .functionMetadata(let metadata):
            facade.functionMetadataEndOffset(metadata.index)
        default:
            endOffset(node.statement)
        }
    }
    mutating func setStartOffsetWithNode(_ facade: inout JSC.JSParseFacade, _ node: Node, _ offset: Int32) {
        setStartOffset(&facade, node, offset)
    }
    mutating func setStartOffset(_ facade: inout JSC.JSParseFacade, _ node: Node, _ offset: Int32) {
        switch node {
        case .clause(let clause):
            setStartOffset(clause, offset)
        case .expression(let expression):
            arena.modify(expression) { $0.startOffset = offset }
        case .functionMetadata(let metadata):
            facade.setFunctionMetadataStartOffset(metadata.index, offset)
        default:
            setStartOffset(node.statement, offset)
        }
    }
    mutating func createClause(_ facade: inout JSC.JSParseFacade, _ expr: Node, _ statements: Node) -> Node {
        .clause(createClause(expr.expressionOrNil, statements.sourceElements))
    }
    mutating func createClauseList(_ facade: inout JSC.JSParseFacade, _ clause: Node) -> Node {
        .clause(createClauseList(clause.caseClause))
    }
    mutating func createClauseList(_ facade: inout JSC.JSParseFacade, _ tail: Node, _ clause: Node) -> Node {
        .clause(createClauseList(tail.caseClause, clause.caseClause))
    }

    // Functions and classes
    mutating func createFunctionMetadata(
        _ facade: inout JSC.JSParseFacade,
        _ startLocation: JSC.JSTokenLocation,
        _ endLocation: JSC.JSTokenLocation,
        _ functionStart: UInt32,
        _ functionNameStart: Int32,
        _ parametersStart: Int32,
        _ implementationVisibility: JSC.ImplementationVisibility,
        _ lexicallyScopedFeatures: JSC.LexicallyScopedFeatures,
        _ constructorKind: JSC.ConstructorKind,
        _ superBinding: JSC.SuperBinding,
        _ parameterCount: UInt32,
        _ mode: JSC.SourceParseMode,
        _ isArrowFunctionBodyExpression: Bool
    ) -> Node {
        .functionMetadata(
            makeFunctionMetadata(
                &facade,
                startLocation,
                endLocation,
                functionStart,
                functionNameStart,
                parametersStart,
                implementationVisibility,
                lexicallyScopedFeatures,
                constructorKind,
                superBinding,
                parameterCount,
                mode,
                isArrowFunctionBodyExpression
            )
        )
    }
    mutating func createFuncDeclStatement(
        _ facade: inout JSC.JSParseFacade,
        _ location: JSC.JSTokenLocation,
        _ functionInfo: FunctionInfo<ASTBuilder>
    ) -> Node {
        .statement(createFuncDeclStatement(&facade, location, FunctionParts(functionInfo)))
    }
    mutating func createFormalParameterList(_ facade: inout JSC.JSParseFacade) -> Node {
        .parameters(index: createFormalParameterList())
    }
    mutating func appendParameter(
        _ facade: inout JSC.JSParseFacade,
        _ list: Node,
        _ pattern: Node,
        _ defaultValue: Node
    ) {
        appendParameter(&facade, list.parameterList, pattern.pattern, defaultValue.expressionOrNil)
    }
    mutating func createRestParameter(
        _ facade: inout JSC.JSParseFacade,
        _ pattern: Node,
        _ numParametersToSkip: Int
    )
        -> Node
    {
        .pattern(createRestParameter(pattern.pattern, numParametersToSkip: numParametersToSkip))
    }
    mutating func createClassDeclStatement(
        _ facade: inout JSC.JSParseFacade,
        _ location: JSC.JSTokenLocation,
        _ classExpression: Node,
        _ classStart: JSC.JSTextPosition,
        _ classEnd: JSC.JSTextPosition
    ) -> Node {
        .statement(createClassDeclStatement(&facade, location, expression(classExpression), classStart, classEnd))
    }

    // Patterns
    mutating func createArrayPattern(_ facade: inout JSC.JSParseFacade, _ location: JSC.JSTokenLocation) -> Node {
        .pattern(createArrayPattern())
    }
    mutating func appendArrayPatternSkipEntry(
        _ facade: inout JSC.JSParseFacade,
        _ node: Node,
        _ location: JSC.JSTokenLocation
    ) {
        appendArrayPatternSkipEntry(node.pattern)
    }
    mutating func appendArrayPatternEntry(
        _ facade: inout JSC.JSParseFacade,
        _ node: Node,
        _ location: JSC.JSTokenLocation,
        _ pattern: Node,
        _ defaultValue: Node
    ) {
        appendArrayPatternEntry(&facade, node.pattern, pattern.pattern, defaultValue.expressionOrNil)
    }
    mutating func appendArrayPatternRestEntry(
        _ facade: inout JSC.JSParseFacade,
        _ node: Node,
        _ location: JSC.JSTokenLocation,
        _ pattern: Node
    ) {
        appendArrayPatternRestEntry(node.pattern, pattern.pattern)
    }
    mutating func finishArrayPattern(
        _ facade: inout JSC.JSParseFacade,
        _ node: Node,
        _ divotStart: JSC.JSTextPosition,
        _ divot: JSC.JSTextPosition,
        _ divotEnd: JSC.JSTextPosition
    ) {
        finishArrayPattern(node.pattern, divotStart, divot, divotEnd)
    }
    mutating func createObjectPattern(_ facade: inout JSC.JSParseFacade, _ location: JSC.JSTokenLocation) -> Node {
        .pattern(createObjectPattern())
    }
    mutating func appendObjectPatternEntry(
        _ facade: inout JSC.JSParseFacade,
        _ node: Node,
        _ location: JSC.JSTokenLocation,
        _ wasString: Bool,
        _ identifier: JSC.JSParseIdentifier,
        _ pattern: Node,
        _ defaultValue: Node
    ) {
        appendObjectPatternEntry(
            &facade,
            node.pattern,
            wasString: wasString,
            identifier,
            pattern.pattern,
            defaultValue.expressionOrNil
        )
    }
    mutating func appendObjectPatternEntry(
        _ facade: inout JSC.JSParseFacade,
        _ node: Node,
        _ location: JSC.JSTokenLocation,
        _ propertyExpression: Node,
        _ pattern: Node,
        _ defaultValue: Node
    ) {
        appendObjectPatternEntry(
            &facade,
            node.pattern,
            propertyExpression: expression(propertyExpression),
            pattern.pattern,
            defaultValue.expressionOrNil
        )
    }
    mutating func appendObjectPatternRestEntry(
        _ facade: inout JSC.JSParseFacade,
        _ node: Node,
        _ location: JSC.JSTokenLocation,
        _ pattern: Node
    ) {
        appendObjectPatternRestEntry(node.pattern, pattern.pattern)
    }
    mutating func setContainsObjectRestElement(
        _ facade: inout JSC.JSParseFacade,
        _ node: Node,
        _ containsRestElement: Bool
    ) {
        setContainsObjectRestElement(node.pattern, containsRestElement)
    }
    mutating func setContainsComputedProperty(
        _ facade: inout JSC.JSParseFacade,
        _ node: Node,
        _ containsComputedProperty: Bool
    ) {
        setContainsComputedProperty(node.pattern, containsComputedProperty)
    }
    mutating func finishObjectPattern(
        _ facade: inout JSC.JSParseFacade,
        _ node: Node,
        _ divotStart: JSC.JSTextPosition,
        _ divot: JSC.JSTextPosition,
        _ divotEnd: JSC.JSTextPosition
    ) {
        finishObjectPattern(node.pattern, divotStart, divot, divotEnd)
    }
    mutating func createBindingLocation(
        _ facade: inout JSC.JSParseFacade,
        _ location: JSC.JSTokenLocation,
        _ boundProperty: JSC.JSParseIdentifier,
        _ start: JSC.JSTextPosition,
        _ end: JSC.JSTextPosition,
        _ context: JSC.AssignmentContext
    ) -> Node {
        .pattern(createBindingLocation(location, boundProperty, start, end, AssignmentContext(context)))
    }
    mutating func createAssignmentElement(
        _ facade: inout JSC.JSParseFacade,
        _ assignmentTarget: Node,
        _ start: JSC.JSTextPosition,
        _ end: JSC.JSTextPosition
    ) -> Node {
        .pattern(createAssignmentElement(&facade, expression(assignmentTarget), start, end))
    }
    func isBindingNode(_ facade: inout JSC.JSParseFacade, _ pattern: Node) -> Bool {
        isBindingNode(pattern.pattern)
    }

    // Module items
    mutating func createModuleName(
        _ facade: inout JSC.JSParseFacade,
        _ location: JSC.JSTokenLocation,
        _ moduleName: JSC.JSParseIdentifier
    ) -> Node {
        .moduleItem(createModuleName(location, moduleName))
    }
    mutating func createImportSpecifier(
        _ facade: inout JSC.JSParseFacade,
        _ location: JSC.JSTokenLocation,
        _ importedName: JSC.JSParseIdentifier,
        _ localName: JSC.JSParseIdentifier
    ) -> Node {
        .moduleItem(createImportSpecifier(location, importedName, localName))
    }
    mutating func createImportSpecifierList(_ facade: inout JSC.JSParseFacade) -> Node {
        .moduleItemList(index: createModuleItemList())
    }
    mutating func appendImportSpecifier(_ facade: inout JSC.JSParseFacade, _ list: Node, _ specifier: Node) {
        appendModuleItem(list.moduleItemList, specifier.moduleItem)
    }
    mutating func createImportAttributesList(_ facade: inout JSC.JSParseFacade) -> Node {
        .moduleItemList(index: createModuleItemList())
    }
    mutating func appendImportAttribute(
        _ facade: inout JSC.JSParseFacade,
        _ list: Node,
        _ key: JSC.JSParseIdentifier,
        _ value: JSC.JSParseIdentifier
    ) {
        appendImportAttribute(list.moduleItemList, key, value)
    }
    mutating func createExportSpecifier(
        _ facade: inout JSC.JSParseFacade,
        _ location: JSC.JSTokenLocation,
        _ localName: JSC.JSParseIdentifier,
        _ exportedName: JSC.JSParseIdentifier
    ) -> Node {
        .moduleItem(createExportSpecifier(location, localName, exportedName))
    }
    mutating func createExportSpecifierList(_ facade: inout JSC.JSParseFacade) -> Node {
        .moduleItemList(index: createModuleItemList())
    }
    mutating func appendExportSpecifier(_ facade: inout JSC.JSParseFacade, _ list: Node, _ specifier: Node) {
        appendModuleItem(list.moduleItemList, specifier.moduleItem)
    }
    mutating func createImportDeclaration(
        _ facade: inout JSC.JSParseFacade,
        _ location: JSC.JSTokenLocation,
        _ type: JSC.ImportDeclarationNode.ImportType,
        _ importSpecifierList: Node,
        _ moduleName: Node,
        _ importAttributesList: Node
    ) -> Node {
        .statement(
            createImportDeclaration(
                location,
                ImportType(type),
                importSpecifierList.moduleItemList,
                moduleName.moduleItem,
                importAttributesList.moduleItemListOrNil
            )
        )
    }
    mutating func createExportAllDeclaration(
        _ facade: inout JSC.JSParseFacade,
        _ location: JSC.JSTokenLocation,
        _ moduleName: Node,
        _ importAttributesList: Node
    ) -> Node {
        .statement(createExportAllDeclaration(location, moduleName.moduleItem, importAttributesList.moduleItemListOrNil))
    }
    mutating func createExportDefaultDeclaration(
        _ facade: inout JSC.JSParseFacade,
        _ location: JSC.JSTokenLocation,
        _ declaration: Node,
        _ localName: JSC.JSParseIdentifier
    ) -> Node {
        .statement(createExportDefaultDeclaration(location, declaration.statement, localName))
    }
    mutating func createExportLocalDeclaration(
        _ facade: inout JSC.JSParseFacade,
        _ location: JSC.JSTokenLocation,
        _ declaration: Node
    ) -> Node {
        .statement(createExportLocalDeclaration(location, declaration.statement))
    }
    mutating func createExportNamedDeclaration(
        _ facade: inout JSC.JSParseFacade,
        _ location: JSC.JSTokenLocation,
        _ exportSpecifierList: Node,
        _ moduleName: Node,
        _ importAttributesList: Node
    ) -> Node {
        .statement(
            createExportNamedDeclaration(
                location,
                exportSpecifierList.moduleItemList,
                moduleName.moduleItemOrNil,
                importAttributesList.moduleItemListOrNil
            )
        )
    }
}

extension ImportType {
    init(_ type: JSC.ImportDeclarationNode.ImportType) {
        self =
            switch type {
            case .Normal: .normal
            case .Deferred: .deferred
            @unknown default: preconditionFailure("no such import type")
            }
    }
}
