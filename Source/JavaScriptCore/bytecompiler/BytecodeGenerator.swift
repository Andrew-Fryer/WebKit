// Copyright (C) 2008-2024 Apple Inc. All rights reserved.
// Copyright (C) 2008 Cameron Zwarich <cwzwarich@uwaterloo.ca>
// Copyright (C) 2012 Igalia, S.L.
//
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions
// are met:
//
// 1.  Redistributions of source code must retain the above copyright
//     notice, this list of conditions and the following disclaimer.
// 2.  Redistributions in binary form must reproduce the above copyright
//     notice, this list of conditions and the following disclaimer in the
//     documentation and/or other materials provided with the distribution.
// 3.  Neither the name of Apple Inc. ("Apple") nor the names of
//     its contributors may be used to endorse or promote products derived
//     from this software without specific prior written permission.
//
// THIS SOFTWARE IS PROVIDED BY APPLE AND ITS CONTRIBUTORS "AS IS" AND ANY
// EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE IMPLIED
// WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
// DISCLAIMED. IN NO EVENT SHALL APPLE OR ITS CONTRIBUTORS BE LIABLE FOR ANY
// DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES
// (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
// LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND
// ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
// (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF
// THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.

internal import JSCSwiftBoundary

typealias GeneratorContext = JSC.BytecodeGeneratorContext

enum ExpectedFunction: UInt8 {
    case noExpectedFunction
    case expectObjectConstructor
    case expectArrayConstructor
}

enum EmitAwait {
    case no
    case yes
}

enum DebuggableCall {
    case no
    case yes
}

enum ThisResolutionType: UInt8 {
    case local
    case scoped
}

enum InvalidPrototypeMode: UInt8 {
    case `throw`
    case ignore
}

// A key of a GeneratorMap: its bits are hashed with one multiply, as WTF's IntHash and PtrHash do.
protocol GeneratorMapKey: Equatable {
    var hashBits: UInt64 { get }
}

// Where a GeneratorMap holds a key, or the slot a miss's append fills: one search serves a lookup and the insert
// after it, as HashMap::add's AddResult does.
enum GeneratorMapProbe {
    case found(position: Int)
    // The empty index slot the key would take; unused while the map scans its entries.
    case absent(slot: Int)
}

// The generator's constant and name maps, kept in insertion order: a small map scans its entries, and a larger one
// keeps an open-addressing index into them. Nothing is removed, so an entry's position is stable.
// Noncopyable, so its tables are owned alone: an append or a write checks no reference count (copy-on-write).
struct GeneratorMap<Key: GeneratorMapKey, Value>: ~Copyable {
    private(set) var entries = UniqueArray<(key: Key, value: Value)>()
    // Slot to entry position + 1, 0 when empty; a power of two in size, at most half full, or empty while the map
    // has at most `scanLimit` entries.
    private var index = UniqueArray<Int32>()

    private static var scanLimit: Int { 8 }

    init() {}

    var count: Int { entries.count }

    // Empties the map for the next generator, keeping its storage (GeneratorScratch): an empty index is the scan
    // the map starts with.
    mutating func removeAll() {
        entries.removeAll()
        index.removeAll()
    }

    // Wrapping arithmetic: each product is the size of storage already allocated, so it cannot overflow.
    var retainedBytes: Int {
        entries.capacity &* MemoryLayout<(key: Key, value: Value)>.stride &+ index.capacity &* MemoryLayout<Int32>.stride
    }

    private static func slot(of key: Key, mask: Int) -> Int {
        Int(truncatingIfNeeded: (key.hashBits &* 0x9E37_79B9_7F4A_7C15) >> 32) & mask
    }

    func probe(for key: Key) -> GeneratorMapProbe {
        if index.isEmpty {
            for position in entries.indices where entries[position].key == key {
                return .found(position: position)
            }
            return .absent(slot: 0)
        }
        let mask = index.count - 1
        var slot = Self.slot(of: key, mask: mask)
        while true {
            let entry = Int(index[slot])
            if entry == 0 {
                return .absent(slot: slot)
            }
            if entries[entry - 1].key == key {
                return .found(position: entry - 1)
            }
            slot = (slot + 1) & mask
        }
    }

    func position(of key: Key) -> Int? {
        guard case .found(let position) = probe(for: key) else {
            return nil
        }
        return position
    }

    func value(at position: Int) -> Value {
        entries[position].value
    }

    // The hashed probe of the in-place lookups (scanLevel, scanAnswer), which returns the value itself, not its
    // position. Out of line: only a map of more than `scanLimit` entries has an index, and the small maps those
    // lookups mostly read take the scan inlined in their caller. The index must not be empty: an empty one has no slot,
    // so its read below would trap.
    // Static, given the two tables' spans (two words each, passed in registers), not a method on the map: a 48-byte
    // map as an out-of-line call's `self` is passed by address, and the map those lookups hold is the value a
    // `borrow` accessor yields (MutableRef.value, UniqueArray's and Span's subscripts), which has no address of its own.
    @inline(never)
    private static func indexedValue(
        of key: Key,
        in entries: Span<(key: Key, value: Value)>,
        index: Span<Int32>
    ) -> Value? {
        // Wrapping: the index is not empty, so its count minus one is its mask.
        let mask = index.count &- 1
        var slot = Self.slot(of: key, mask: mask)
        while true {
            let entry = Int(index[slot])
            if entry == 0 {
                return nil
            }
            // Wrapping: a non-zero slot holds a position + 1, at most entries.count.
            let position = entry &- 1
            if entries[position].key == key {
                return entries[position].value
            }
            // Wrapping: slot is at most mask.
            slot = (slot &+ 1) & mask
        }
    }

    private mutating func rebuildIndex(capacity: Int) {
        // In the storage the index has, which a reused map keeps (GeneratorScratch).
        index.removeAll()
        index.append(copying: repeatElement(0, count: capacity))
        let mask = capacity - 1
        for position in entries.indices {
            var slot = Self.slot(of: entries[position].key, mask: mask)
            while index[slot] != 0 {
                slot = (slot + 1) & mask
            }
            index[slot] = Int32(position + 1)
        }
    }

    // Room for `capacity` entries without growing: the entries, and the index too when they would need one.
    mutating func reserveCapacity(_ capacity: Int) {
        entries.reserveCapacity(capacity)
        if capacity > Self.scanLimit {
            var indexCapacity = 4 * Self.scanLimit
            while indexCapacity < 2 * capacity {
                indexCapacity *= 2
            }
            if indexCapacity > index.count {
                rebuildIndex(capacity: indexCapacity)
            }
        }
    }

    // Appends the entry, growing the index as needed, and returns whether the index still lacks the entry's slot:
    // it has none while the map scans, and a rebuilt index has it already.
    private mutating func appendEntry(_ key: Key, _ value: Value) -> Bool {
        entries.appendWithoutInlinedGrowth((key: key, value: value))
        if index.isEmpty {
            if entries.count > Self.scanLimit {
                rebuildIndex(capacity: 4 * Self.scanLimit)
            }
            return false
        }
        if 2 * entries.count > index.count {
            rebuildIndex(capacity: 2 * index.count)
            return false
        }
        return true
    }

    // A miss's append: `slot` is what `probe(for: key)` returned, the map unchanged since, so nothing is searched again.
    mutating func append(_ key: Key, _ value: Value, at slot: Int) {
        if appendEntry(key, value) {
            assert(index[slot] == 0)
            index[slot] = Int32(entries.count)
        }
    }

    // The key must not be in the map.
    mutating func append(_ key: Key, _ value: Value) {
        guard appendEntry(key, value) else {
            return
        }
        let mask = index.count - 1
        var slot = Self.slot(of: key, mask: mask)
        while index[slot] != 0 {
            slot = (slot + 1) & mask
        }
        index[slot] = Int32(entries.count)
    }

    subscript(key: Key) -> Value? {
        guard let position = position(of: key) else { return nil }
        return entries[position].value
    }

    // The generator never removes an entry, so a value is set and never cleared.
    mutating func set(_ value: Value, for key: Key) {
        switch probe(for: key) {
        case .found(let position):
            entries[position].value = value
        case .absent(let slot):
            append(key, value, at: slot)
        }
    }
}

// The TDZ maps' levels, read and written in place: an entry's identifier is copied (a reference count) only when the
// map becomes a TDZ link.
// A generator's maps are kept for the next generator, which may run on another thread (GeneratorScratch).
extension GeneratorMap: Sendable where Key: Sendable, Value: Sendable {}

extension GeneratorMap where Value == BytecodeGenerator.TDZMapEntry {
    // The key's level, read in place: the map is neither copied nor looked up again by position. Always inlined, into
    // its only caller (needsTDZCheck, once per TDZ level visited), so that the scan of a small map has no call; a map
    // with an index takes the out-of-line probe.
    @inline(__always)
    func scanLevel(of key: Key) -> BytecodeGenerator.TDZNecessityLevel? {
        let entries = self.entries.span
        let index = self.index.span
        if !index.isEmpty {
            return Self.indexedValue(of: key, in: entries, index: index)?.level
        }
        var position = 0
        while position < entries.count {
            if entries[position].key == key {
                return entries[position].value.level
            }
            // Wrapping: position < entries.count, so position + 1 cannot overflow.
            position &+= 1
        }
        return nil
    }

    mutating func setLevel(_ level: BytecodeGenerator.TDZNecessityLevel, at position: Int) {
        entries[position].value.level = level
    }
}

// The parent TDZ link's cached answers (GeneratorScratch.parentTDZAnswers).
extension GeneratorMap where Value == Bool {
    // The key's answer, read in place, as scanLevel reads a level. Always inlined, into its only caller
    // (parentTDZLinkContains, once per lookup that reaches the parent link).
    @inline(__always)
    func scanAnswer(of key: Key) -> Bool? {
        let entries = self.entries.span
        let index = self.index.span
        if !index.isEmpty {
            return Self.indexedValue(of: key, in: entries, index: index)
        }
        var position = 0
        while position < entries.count {
            if entries[position].key == key {
                return entries[position].value
            }
            // Wrapping: position < entries.count, so position + 1 cannot overflow.
            position &+= 1
        }
        return nil
    }
}

extension GeneratorMap where Value == Void {
    func contains(_ key: Key) -> Bool {
        position(of: key) != nil
    }

    // Whether the key was absent, as HashSet::add's isNewEntry: a key already present stays where it is.
    @discardableResult
    mutating func insert(_ key: Key) -> Bool {
        guard case .absent(let slot) = probe(for: key) else {
            return false
        }
        append(key, (), at: slot)
        return true
    }
}

// A node index is its position in its family's buffer, unique within the parse.
extension ASTNodeIndex: GeneratorMapKey {
    var hashBits: UInt64 { UInt64(index) }
}

// An expression handle's kind and index together are unique within the parse, and every copy carries the same bits.
extension ExprID: GeneratorMapKey {
    var hashBits: UInt64 { UInt64(raw) }
}

struct CodeGenerationMode: OptionSet {
    let rawValue: UInt8

    static let typeProfiler = CodeGenerationMode(rawValue: 1 << 1)
    static let controlFlowProfiler = CodeGenerationMode(rawValue: 1 << 2)
    static let debugger = CodeGenerationMode(rawValue: 1 << 0)
}

// MARK: CallArguments

// CallFrame::headerSizeInRegisters.
// FIXME: Read CallFrame::headerSizeInRegisters when the Swift module imports CallFrame.
let callFrameHeaderSizeInRegisters = JSC.CallFrameSlot.argumentCountIncludingThis.rawValue + 1

// The registers of a call frame being built: `this` first, then the arguments, in a fresh descending range. It holds
// a reference to each until `release(in:)`, which releases them.
// The messages of the static errors the generator throws; each becomes an identifier once per generator.
enum StaticErrorMessage: Int, CaseIterable {
    case undefinedPrivateGetter
    case undefinedPrivateSetter
    case iteratorResultNotObject
    case propertyOfUndefinedOrNull
    case destructureNullOrUndefined
    case superclassNotConstructor
    case derivedConstructorReturnedNonObject
    case staticFieldNamedPrototype
    case constructorWithoutNew
    case classConstructorWithoutNew
    case staticPrivateMethodOrAccessor
    case staticPrivateMethodOrAccessorOfNonObject
    case superCalledTwice
    case yieldDelegateWithoutThrow
    case postfixIncrementNotReference
    case postfixDecrementNotReference
    case prefixIncrementNotReference
    case prefixDecrementNotReference
    case deleteSuperProperty
    case assignmentNotReference
    case forInNotReference
    case forOfNotReference

    var text: Swift.String {
        switch self {
        case .yieldDelegateWithoutThrow: "The iterator, to which yield* delegated iteration, does not have a 'throw' method."
        case .postfixIncrementNotReference: "Postfix ++ operator applied to value that is not a reference."
        case .postfixDecrementNotReference: "Postfix -- operator applied to value that is not a reference."
        case .prefixIncrementNotReference: "Prefix ++ operator applied to value that is not a reference."
        case .prefixDecrementNotReference: "Prefix -- operator applied to value that is not a reference."
        case .deleteSuperProperty: "Cannot delete a super property"
        case .assignmentNotReference: "Left side of assignment is not a reference."
        case .forInNotReference: "Left side of for-in statement is not a reference."
        case .forOfNotReference: "Left side of for-of statement is not a reference."
        case .undefinedPrivateGetter: "Trying to access an undefined private getter"
        case .undefinedPrivateSetter: "Trying to access an undefined private setter"
        case .iteratorResultNotObject: "Iterator result interface is not an object."
        case .propertyOfUndefinedOrNull: "Cannot access property of undefined or null"
        case .destructureNullOrUndefined: "Cannot destructure null or undefined value"
        case .superclassNotConstructor: "The superclass is not a constructor."
        case .derivedConstructorReturnedNonObject: "Cannot return a non-object type in the constructor of a derived class."
        case .staticFieldNamedPrototype: "Cannot declare a static field named 'prototype'"
        case .constructorWithoutNew: "Cannot call a constructor without |new|"
        case .classConstructorWithoutNew: "Cannot call a class constructor without |new|"
        case .staticPrivateMethodOrAccessor: "Cannot access static private method or accessor"
        case .staticPrivateMethodOrAccessorOfNonObject: "Cannot access static private method or accessor of a non-Object"
        case .superCalledTwice: "'super()' can't be called more than once in a constructor."
        }
    }
}

struct CallArguments: ~Copyable {
    let argumentsNode: ArgumentsNode?
    // The registers are a sequential range of locals: `this` is the highest, `highest`, each argument the next one
    // down, then one or two for alignment; `registerCount` of them, none once released.
    var highest: RegisterID
    var registerCount: Int
    var argumentCount: Int

    var thisRegister: RegisterID { highest }
    func argumentRegister(_ i: Int) -> RegisterID {
        precondition(i + 1 < argumentCount)
        return highest.localBelow(i + 1)
    }
    var stackOffset: UInt32 { UInt32(bitPattern: -highest.index + callFrameHeaderSizeInRegisters) }
    var argumentCountIncludingThis: UInt32 { UInt32(argumentCount) }
}

// MARK: Class element definitions

// FIXME: Use UnlinkedFunctionExecutable::ClassElementDefinition when Swift imports the executable, a cell it drops.
// UnlinkedFunctionExecutable::ClassElementDefinition's fields; the context's
// class-field-initializer member takes these and builds the executable's.
struct ClassElementDefinition {
    enum Kind: UInt8 {
        case fieldWithLiteralPropertyKey = 0
        case fieldWithComputedPropertyKey = 1
        case fieldWithPrivatePropertyKey = 2
        case staticInitializationBlock = 3
    }

    var ident: JSC.Identifier
    var position: JSC.JSTextPosition
    var initializerPosition: JSC.JSTextPosition?
    var kind: Kind
}

// MARK: Variable

struct Variable {
    enum Kind: UInt8 {
        case normalVariable
        case specialVariable
    }

    // The name's key, minted by the context: the code that compares a variable's name or hands it to the context
    // (a constant, a symbol table or TDZ lookup) passes the key, so a variable copies no Identifier.
    let key: IdentifierKey
    let offset: JSC.VarOffset
    let local: RegisterID?
    private var attributes: UInt32
    private let kind: Kind
    private let tableConstantIndex: Int32
    private let isLexicallyScoped: Bool

    init(key: IdentifierKey) {
        self.key = key
        offset = JSC.VarOffset()
        local = nil
        attributes = 0
        // This is somewhat meaningless here for this kind of Variable.
        kind = .normalVariable
        // This is meaningless here for this kind of Variable.
        tableConstantIndex = 0
        isLexicallyScoped = false
    }

    init(
        key: IdentifierKey,
        offset: JSC.VarOffset,
        local: RegisterID?,
        attributes: UInt32,
        kind: Kind,
        symbolTableConstantIndex: Int32,
        isLexicallyScoped: Bool
    ) {
        self.key = key
        self.offset = offset
        self.local = local
        self.attributes = attributes
        self.kind = kind
        tableConstantIndex = symbolTableConstantIndex
        self.isLexicallyScoped = isLexicallyScoped
    }

    // If it's unset, then it is a non-locally-scoped variable. If it is set, then it could be
    // a stack variable, a scoped variable in a local scope, or a variable captured in the
    // direct arguments object.
    var isResolved: Bool { offset.kind() != JSC.VarKind.Invalid }

    var symbolTableConstantIndex: Int32 {
        assert(isResolved && !isSpecial)
        return tableConstantIndex
    }

    var isLocal: Bool { offset.isStack() }
    var isReadOnly: Bool { attributes & JSC.PropertyAttribute.ReadOnly.rawValue != 0 }
    var isSpecial: Bool { kind != .normalVariable }
    var isConst: Bool { isReadOnly && isLexicallyScoped }

    mutating func setIsReadOnly() { attributes |= JSC.PropertyAttribute.ReadOnly.rawValue }

    // Variable's defaulted operator==, member by member, as numbers a for-in context keeps in the scratch: the
    // identifiers by their uniqued strings (`key`), the offsets by kind and raw offset (an invalid offset's is always
    // UINT_MAX, and rawOffset asserts a valid one), the locals by register.
    struct Identity: Equatable, Sendable {
        let key: IdentifierKey
        let offsetKind: UInt8
        // UInt32.max for an invalid offset, which has no raw offset.
        let rawOffset: UInt32
        let local: RegisterID?
        let attributes: UInt32
        let kind: Kind
        let tableConstantIndex: Int32
        let isLexicallyScoped: Bool
    }

    var identity: Identity {
        Identity(
            key: key,
            offsetKind: offset.kind().rawValue,
            rawOffset: offset.kind() == JSC.VarKind.Invalid ? UInt32.max : UInt32(offset.rawOffset()),
            local: local,
            attributes: attributes,
            kind: kind,
            tableConstantIndex: tableConstantIndex,
            isLexicallyScoped: isLexicallyScoped
        )
    }
}

// MARK: Completion records

// https://tc39.github.io/ecma262/#sec-completion-record-specification-type
//
// For the Break and Continue cases, instead of using the Break and Continue enum values
// below, we use the unique jumpID of the break and continue statement as the encoding
// for the CompletionType value. emitFinallyCompletion() uses this jumpID value later
// to determine the appropriate jump target to jump to after executing the relevant finally
// blocks. The jumpID is computed as:
//     jumpID = bytecodeOffset (of the break/continue node) + CompletionType::NumberOfTypes.
// Hence, there won't be any collision between jumpIDs and CompletionType enums.
struct CompletionType: RawRepresentable, Equatable {
    let rawValue: Int32

    static let normal = CompletionType(rawValue: 0)
    static let `throw` = CompletionType(rawValue: 1)
    static let `return` = CompletionType(rawValue: 2)
    static let numberOfTypes = CompletionType(rawValue: 3)

    init(rawValue: Int32) { self.rawValue = rawValue }

    // bytecodeOffsetToJumpID
    init(jumpIDForBytecodeOffset offset: UInt32) {
        let jumpIDAsInt = Int32(offset) + Self.numberOfTypes.rawValue
        assert(jumpIDAsInt >= Self.numberOfTypes.rawValue)
        rawValue = jumpIDAsInt
    }
}

struct FinallyJump {
    let jumpID: CompletionType
    let targetLexicalScopeIndex: Int32
    // Holds a reference to the label, released with the finally context.
    let targetLabel: Label
}

// A finally context's place in `BytecodeGenerator.finallyContexts`, which links each context to its outer one.
struct FinallyContextID: Equatable {
    let index: Int
}

// A finally context's links and completion record, read out of the context where a jump or a return goes through it:
// the context's jumps stay where they lie.
struct FinallyCompletion {
    let outerContext: FinallyContextID?
    let finallyLabel: Label
    let completionTypeRegister: RegisterID
    let completionValueRegister: RegisterID
}

// Noncopyable, as the C++ FinallyContext in its Vector: its jumps have one owner, so a registered jump checks no
// reference count.
struct FinallyContext: ~Copyable {
    let outerContext: FinallyContextID?
    let finallyLabel: Label
    private(set) var numberOfBreaksOrContinues: UInt32 = 0
    private(set) var handlesReturns = false
    private(set) var jumps = UniqueArray<FinallyJump>()
    let completionTypeRegister: RegisterID
    let completionValueRegister: RegisterID

    // The completion record's registers are made and referenced by BytecodeGenerator.newFinallyContext(finallyLabel:in:).
    init(outerContext: FinallyContextID?, finallyLabel: Label, completionTypeRegister: RegisterID, completionValueRegister: RegisterID) {
        self.outerContext = outerContext
        self.finallyLabel = finallyLabel
        self.completionTypeRegister = completionTypeRegister
        self.completionValueRegister = completionValueRegister
    }

    var completion: FinallyCompletion {
        FinallyCompletion(
            outerContext: outerContext,
            finallyLabel: finallyLabel,
            completionTypeRegister: completionTypeRegister,
            completionValueRegister: completionValueRegister
        )
    }

    mutating func incNumberOfBreaksOrContinues() {
        numberOfBreaksOrContinues += 1
    }

    mutating func setHandlesReturns() { handlesReturns = true }

    // The caller has taken a reference to `targetLabel` for the jump.
    mutating func registerJump(_ jumpID: CompletionType, lexicalScopeIndex: Int32, targetLabel: Label) {
        jumps.append(FinallyJump(jumpID: jumpID, targetLexicalScopeIndex: lexicalScopeIndex, targetLabel: targetLabel))
    }
}

enum ControlFlowScope {
    case label(lexicalScopeIndex: Int32)
    case finally(lexicalScopeIndex: Int32, FinallyContextID)

    var lexicalScopeIndex: Int32 {
        switch self {
        case .label(let index), .finally(let index, _): index
        }
    }

    var isFinallyScope: Bool { if case .finally = self { true } else { false } }
}

// MARK: ForInContext

// Noncopyable, as the C++ ForInContext on its stack: its instruction lists have one owner.
struct ForInContext: ~Copyable {
    // The registers an enumerator instruction reads, read out of the context where it lies.
    struct Enumeration {
        let mode: RegisterID
        let propertyOffset: RegisterID
        let enumerator: RegisterID
    }

    struct GetInst {
        let instIndex: UInt32
        let propertyRegIndex: Int32
    }
    typealias PutInst = GetInst
    typealias InInst = GetInst
    struct HasOwnPropertyJumpInst {
        let branchInstIndex: UInt32
        let genericPathTarget: UInt32
    }

    // Each register is referenced from pushForInScope until popForInScope.
    let local: RegisterID
    let propertyName: RegisterID
    let propertyOffset: RegisterID
    let enumerator: RegisterID
    let mode: RegisterID
    let baseVariable: Variable.Identity?
    private(set) var isValid = true
    let bodyBytecodeStartOffset: UInt32
    private(set) var inInsts = UniqueArray<InInst>()
    private(set) var getInsts = UniqueArray<GetInst>()
    private(set) var putInsts = UniqueArray<PutInst>()
    private(set) var hasOwnPropertyJumpInsts = UniqueArray<HasOwnPropertyJumpInst>()

    init(
        local: RegisterID,
        propertyName: RegisterID,
        propertyOffset: RegisterID,
        enumerator: RegisterID,
        mode: RegisterID,
        baseVariable: Variable.Identity?,
        bodyBytecodeStartOffset: UInt32
    ) {
        self.local = local
        self.propertyName = propertyName
        self.propertyOffset = propertyOffset
        self.enumerator = enumerator
        self.mode = mode
        self.baseVariable = baseVariable
        self.bodyBytecodeStartOffset = bodyBytecodeStartOffset
    }

    var enumeration: Enumeration { Enumeration(mode: mode, propertyOffset: propertyOffset, enumerator: enumerator) }

    mutating func addGetInst(_ instIndex: UInt32, propertyRegIndex: Int32) {
        getInsts.append(GetInst(instIndex: instIndex, propertyRegIndex: propertyRegIndex))
    }

    mutating func addPutInst(_ instIndex: UInt32, propertyRegIndex: Int32) {
        putInsts.append(PutInst(instIndex: instIndex, propertyRegIndex: propertyRegIndex))
    }

    mutating func addInInst(_ instIndex: UInt32, propertyRegIndex: Int32) {
        inInsts.append(InInst(instIndex: instIndex, propertyRegIndex: propertyRegIndex))
    }

    mutating func addHasOwnPropertyJump(_ branchInstIndex: UInt32, genericPathTarget: UInt32) {
        hasOwnPropertyJumpInsts.append(HasOwnPropertyJumpInst(branchInstIndex: branchInstIndex, genericPathTarget: genericPathTarget))
    }

    func finalize(_ generator: inout BytecodeGenerator, bodyBytecodeEndOffset: UInt32, in context: inout GeneratorContext) {
        // Lexically invalidating ForInContexts is kind of weak sauce, but it only occurs if
        // either of the following conditions is true:
        //
        // (1) The loop iteration variable is re-assigned within the body of the loop.
        // (2) The loop iteration variable is captured in the lexical scope of the function.
        //
        // These two situations occur sufficiently rarely that it's okay to use this style of
        // "analysis" to make iteration faster. If we didn't want to do this, we would either have
        // to perform some flow-sensitive analysis to see if/when the loop iteration variable was
        // reassigned, or we'd have to resort to runtime checks to see if the variable had been
        // reassigned from its original value.

        let escaped = context.rangeDefinesLocal(bodyBytecodeStartOffset, bodyBytecodeEndOffset, local.virtualRegister)
        if !escaped {
            return
        }

        for position in getInsts.indices {
            let inst = getInsts[position]
            let bytecode = OpEnumeratorGetByVal.decode(at: Int(inst.instIndex), of: &generator.sink, context: &context)
            let valueProfile = generator.nextValueProfileIndex(in: &context)
            // Change the opcode to get_by_val.
            // 1. dst stays the same.
            // 2. base stays the same.
            // 3. property gets switched to the original property.
            generator.overwriteInstruction(
                at: inst.instIndex,
                OpEnumeratorGetByVal.opcodeID,
                length: OpEnumeratorGetByVal.length,
                in: &context
            ) { sink, context in
                OpGetByVal.emit(
                    into: &sink,
                    context: &context,
                    dst: bytecode.dst,
                    base: bytecode.base,
                    property: JSC.VirtualRegister(inst.propertyRegIndex),
                    valueProfile: valueProfile
                )
            }
        }

        for position in inInsts.indices {
            let inst = inInsts[position]
            let bytecode = OpEnumeratorInByVal.decode(at: Int(inst.instIndex), of: &generator.sink, context: &context)
            generator.overwriteInstruction(
                at: inst.instIndex,
                OpEnumeratorInByVal.opcodeID,
                length: OpEnumeratorInByVal.length,
                in: &context
            ) { sink, context in
                OpInByVal.emit(
                    into: &sink,
                    context: &context,
                    dst: bytecode.dst,
                    base: bytecode.base,
                    property: JSC.VirtualRegister(inst.propertyRegIndex)
                )
            }
        }

        for position in putInsts.indices {
            let inst = putInsts[position]
            let bytecode = OpEnumeratorPutByVal.decode(at: Int(inst.instIndex), of: &generator.sink, context: &context)
            generator.overwriteInstruction(
                at: inst.instIndex,
                OpEnumeratorPutByVal.opcodeID,
                length: OpEnumeratorPutByVal.length,
                in: &context
            ) { sink, context in
                OpPutByVal.emit(
                    into: &sink,
                    context: &context,
                    base: bytecode.base,
                    property: JSC.VirtualRegister(inst.propertyRegIndex),
                    value: bytecode.value,
                    ecmaMode: bytecode.ecmaMode
                )
            }
        }

        for position in hasOwnPropertyJumpInsts.indices {
            let jump = hasOwnPropertyJumpInsts[position]
            let branchOffset = Int(jump.branchInstIndex)
            let size = OpcodeSize(ofInstructionStartingWith: generator.sink.instructionByte(at: branchOffset, in: &context))
            precondition(
                generator.sink.instructionByte(at: branchOffset + size.firstOperandOffset - 1, in: &context) == OpJneqPtr.opcodeID.rawValue
            )
            precondition(size == .wide32)
            // Both are offsets into the stream, which is shorter than 2^31 bytes, so the difference does not overflow.
            let target = Int32(truncatingIfNeeded: jump.genericPathTarget) &- Int32(truncatingIfNeeded: jump.branchInstIndex)
            generator.overwriteInstruction(
                at: jump.branchInstIndex,
                OpJneqPtr.opcodeID,
                length: OpJneqPtr.length,
                in: &context
            ) { sink, context in
                OpJmp.emit(into: &sink, context: &context, targetLabel: .offset(target))
            }
        }

        // We might've just changed the last bytecode that was emitted.
        generator.disablePeepholeOptimization()
    }
}

// MARK: Try ranges and using scopes

// A try's place in `BytecodeGenerator.tryData`.
struct TryDataID: Equatable {
    let index: Int
}

struct TryData {
    // Holds a reference to the handler's label.
    var target: Label
    let handlerType: JSC.HandlerType
}

struct TryContext {
    let start: Label
    let tryData: TryDataID
}

struct TryRange {
    let start: Label
    let end: Label
    let tryData: TryDataID
}

struct UsingSlot {
    let value: RegisterID
    let method: RegisterID
    var reached: RegisterID?
    var isAsync = false
}

// Noncopyable, as the C++ scope on its stack: its slots have one owner.
struct UsingScope: ~Copyable {
    var slots = UniqueArray<UsingSlot>()
    var nextSlot: UInt32 = 0
    var hasAwaitUsing = false
}

struct SwitchInfo {
    let bytecodeOffset: UInt32
    let switchType: JSC.SwitchInfo.SwitchType
    // The jump table the switch instruction names, kept here so that endSwitch does not read it back from the stream.
    let tableIndex: UInt32
}

// The code block's traits the generator reads, fixed when the generate entry made the code block.
struct CodeBlockTraits {
    let isConstructor: Bool
    let isArrowFunction: Bool
    let isClassContext: Bool
    let privateBrandRequirement: JSC.PrivateBrandRequirement
    let constructorKind: JSC.ConstructorKind
    let superBinding: JSC.SuperBinding
    let scriptMode: JSC.JSParserScriptMode
    let needsClassFieldInitializer: JSC.NeedsClassFieldInitializer
    let parseMode: JSC.SourceParseMode
    let evalContextType: JSC.EvalContextType
    let isBuiltinFunction: Bool
    let isBuiltinDefaultClassConstructor: Bool
    let isArrowFunctionContext: Bool
    let derivedContextType: JSC.DerivedContextType
}

// MARK: BytecodeGenerator

// The generator's growable tables and stacks, in one value, so that a generator allocates no buffer per table it
// touches. A parsed root's cell keeps the last generator's scratch, emptied, for the next one, and lends it to the
// generator in place with the root (ParsedRootSwift.withRootAndGeneratorScratch), and nothing in it is read before it
// is written, so a reused scratch generates what a new one does. Every stack and list is empty when the generator
// ends, or emptied after it.
struct GeneratorScratch: ~Copyable, Sendable {
    // The sink's labels: the generator swaps them in at its start and back at its end.
    var labels = LabelPool()
    var registers = RegisterPool()
    var labelScopes = LabelScopeStack<IdentifierKey>()
    var staticPropertyAnalyzer = StaticPropertyAnalyzer()
    var functions = GeneratorMap<IdentifierKey, Void>()
    var identifierMap = GeneratorMap<IdentifierKey, UInt32>()
    var jsValueMap = GeneratorMap<BytecodeGenerator.ConstantKey, UInt32>()
    // A string's constant register, not its value: the scratch outlives the generate call, and the value does not.
    var stringMap = GeneratorMap<IdentifierKey, RegisterID>()
    // A destructuring pattern's "Cannot destructure property" message constant, by the pattern's first property name.
    var destructuringErrorMessages = GeneratorMap<IdentifierKey, RegisterID>()
    var controlFlowScopeStack = UniqueArray<ControlFlowScope>()
    var optionalChainTargetStack = UniqueArray<Label>()
    var tryRanges = UniqueArray<TryRange>()
    var privateNameRegisters = UniqueArray<RegisterID>()
    var loadedPrivateNames = UniqueArray<IdentifierKey>()
    // Whether the parent TDZ link's chain holds a name, by name, as the context answered (parentTDZLinkContains).
    var parentTDZAnswers = GeneratorMap<IdentifierKey, Bool>()
    // The generator's stacks and lists, used in place: each is empty between generators and keeps its storage.
    var lexicalScopeStack = UniqueArray<BytecodeGenerator.LexicalScopeStackEntry>()
    var functionsToInitialize = UniqueArray<BytecodeGenerator.FunctionToInitialize>()
    var tdzStack = UniqueArray<BytecodeGenerator.TDZStackEntry>()
    // The maps of popped TDZ entries, emptied, as many as the deepest TDZ nesting so far (counted in retainedBytes).
    var spareTDZMaps = UniqueArray<BytecodeGenerator.TDZMap>()
    var privateNamesStack = UniqueArray<JSC.JSGenPrivateNames>()
    var finallyContexts = UniqueArray<FinallyContext>()
    var switchContextStack = UniqueArray<SwitchInfo>()
    // The clause lists of switches no longer being emitted, emptied, as many as the deepest switch nesting so far
    // (counted in retainedBytes).
    var spareSwitchClauses = UniqueArray<SwitchClauses>()
    var tryContextStack = UniqueArray<TryContext>()
    var usingScopeStack = UniqueArray<UsingScope>()
    // FIXME: Restore overflow checking with UnsafeVectorOverflow once SegmentVector supports it.
    // https://bugs.webkit.org/show_bug.cgi?id=165980
    var forInContextStack = UniqueArray<ForInContext>()
    var tryData = UniqueArray<TryData>()
    // A big integer's constant register, not its value (as stringMap).
    var bigIntMap = GeneratorMap<BytecodeGenerator.BigIntKey, RegisterID>()
    // By JSC.LinkTimeConstant's raw value; a function uses a few, so the map scans.
    var linkTimeConstantRegisters = GeneratorMap<BytecodeGenerator.LinkTimeConstantKey, RegisterID>()
    // By StaticErrorMessage; empty until the generator's first static error.
    var staticErrorMessageIdentifiers = UniqueArray<JSC.Identifier?>()
    var exceptionHandlersToEmit = UniqueArray<BytecodeGenerator.CatchEntry>()
    // The lists a construct's emission holds while it runs (counted in retainedBytes): a call's or a spread array's
    // argument registers and a string concatenation's temporaries, a spread's element bits, a concatenation's
    // operands, a switch's jump table; a function's or a pattern's bound names and an object rest's excluded names,
    // the names paired with their registers while a function's parameters or a loop's scope move, and the TDZ links and
    // levels an object pattern preserves while it binds (PreservedTDZStack).
    var registerLists = GeneratorListPool<RegisterID>()
    var identifierLists = GeneratorListPool<JSC.Identifier>()
    var identifierRegisterLists = GeneratorListPool<(identifier: JSC.Identifier, register: RegisterID)>()
    var spreadBitLists = GeneratorListPool<Bool>()
    var expressionLists = GeneratorListPool<ExprID>()
    var jumpTableLists = GeneratorListPool<Int32>()
    var tdzLinkLists = GeneratorListPool<JSC.JSGenTDZLink>()
    var tdzLevelLists = GeneratorListPool<BytecodeGenerator.TDZNecessityLevel>()

    // The stacks and lists above that a generator added to, so that emptying the scratch reads only those (most
    // functions use few): every place that adds to one inserts its table first. A table outside the set is empty.
    struct Tables: OptionSet {
        let rawValue: UInt32

        static let controlFlowScopeStack = Tables(rawValue: 1 << 0)
        static let optionalChainTargetStack = Tables(rawValue: 1 << 1)
        static let tryRanges = Tables(rawValue: 1 << 2)
        static let privateNameRegisters = Tables(rawValue: 1 << 3)
        static let loadedPrivateNames = Tables(rawValue: 1 << 4)
        static let lexicalScopeStack = Tables(rawValue: 1 << 5)
        static let functionsToInitialize = Tables(rawValue: 1 << 6)
        static let privateNamesStack = Tables(rawValue: 1 << 7)
        static let finallyContexts = Tables(rawValue: 1 << 8)
        static let switchContextStack = Tables(rawValue: 1 << 9)
        static let tryContextStack = Tables(rawValue: 1 << 10)
        static let usingScopeStack = Tables(rawValue: 1 << 11)
        static let forInContextStack = Tables(rawValue: 1 << 12)
        static let tryData = Tables(rawValue: 1 << 13)
        static let staticErrorMessageIdentifiers = Tables(rawValue: 1 << 14)
        static let exceptionHandlersToEmit = Tables(rawValue: 1 << 15)
    }
    var usedTables: Tables = []
    // Generators left before `removeAll(keepingAtMost:)` next sums the storage: 0 for a new scratch, so the first
    // generator's is checked.
    private var generationsUntilSizeCheck: UInt8 = 0

    init() {}

    // Every table empty for the next generator, as `removeAll`, or the storage freed when it is more than
    // `maximumBytes`. Out of line, so that the size is read where the scratch lies, not from a copy of it in the cell's
    // lend (ParsedRootSwift.swift).
    //
    // The size is the sum of every table's capacity, about 40 loads and multiplications, so it is read after every
    // 16th generator rather than after each. A scratch a large function grew is then freed after at most 15 more
    // generators of its cell, or when the cell is released; until then each table holds no more than the most one of
    // those generators needed of it, since emptying a table keeps its storage and only a generator grows it.
    @inline(never)
    mutating func removeAll(keepingAtMost maximumBytes: Int) {
        if generationsUntilSizeCheck == 0 {
            guard retainedBytes <= maximumBytes else {
                self = GeneratorScratch()
                return
            }
            generationsUntilSizeCheck = 15
        } else {
            generationsUntilSizeCheck &-= 1
        }
        removeAll()
    }

    // Every table empty, as a new scratch's; the storage stays.
    mutating func removeAll() {
        labels.removeAll()
        registers.removeAll()
        labelScopes.removeAll()
        staticPropertyAnalyzer.removeAll()
        functions.removeAll()
        identifierMap.removeAll()
        jsValueMap.removeAll()
        stringMap.removeAll()
        destructuringErrorMessages.removeAll()
        bigIntMap.removeAll()
        linkTimeConstantRegisters.removeAll()
        parentTDZAnswers.removeAll()
        // Only the tables the generator used are read: an unused one's storage is not touched.
        let used = usedTables
        usedTables = []
        GeneratorScratch.empty(&controlFlowScopeStack, used.contains(.controlFlowScopeStack))
        GeneratorScratch.empty(&optionalChainTargetStack, used.contains(.optionalChainTargetStack))
        GeneratorScratch.empty(&tryRanges, used.contains(.tryRanges))
        GeneratorScratch.empty(&privateNameRegisters, used.contains(.privateNameRegisters))
        GeneratorScratch.empty(&loadedPrivateNames, used.contains(.loadedPrivateNames))
        GeneratorScratch.empty(&lexicalScopeStack, used.contains(.lexicalScopeStack))
        GeneratorScratch.empty(&functionsToInitialize, used.contains(.functionsToInitialize))
        while !tdzStack.isEmpty {
            let entry = tdzStack.removeLast()
            var map = entry.map
            map.removeAll()
            spareTDZMaps.append(map)
        }
        GeneratorScratch.empty(&privateNamesStack, used.contains(.privateNamesStack))
        GeneratorScratch.empty(&finallyContexts, used.contains(.finallyContexts))
        GeneratorScratch.empty(&switchContextStack, used.contains(.switchContextStack))
        GeneratorScratch.empty(&tryContextStack, used.contains(.tryContextStack))
        GeneratorScratch.empty(&usingScopeStack, used.contains(.usingScopeStack))
        GeneratorScratch.empty(&forInContextStack, used.contains(.forInContextStack))
        GeneratorScratch.empty(&tryData, used.contains(.tryData))
        GeneratorScratch.empty(&staticErrorMessageIdentifiers, used.contains(.staticErrorMessageIdentifiers))
        GeneratorScratch.empty(&exceptionHandlersToEmit, used.contains(.exceptionHandlersToEmit))
    }

    // A UniqueArray has one owner, so emptying it checks no uniqueness.
    private static func empty<Element: ~Copyable>(_ array: inout UniqueArray<Element>, _ wasUsed: Bool) {
        guard wasUsed else {
            assert(array.isEmpty)
            return
        }
        array.removeAll()
    }

    // The innermost for-in context enumerating into `property`, as an index in forInContextStack, if any.
    func innermostForInContext(enumerating property: RegisterID) -> Int? {
        var index = forInContextStack.count
        while index > 0 {
            index -= 1
            if forInContextStack[index].local == property {
                return index
            }
        }
        return nil
    }

    // What the scratch keeps allocated (the tables a large function grows; the small stacks are not counted). Each
    // term is the size of allocated storage, so the sum cannot overflow and wraps without a check.
    var retainedBytes: Int {
        labels.retainedBytes &+ registers.retainedBytes &+ labelScopes.retainedBytes &+ staticPropertyAnalyzer.retainedBytes
            &+ functions.retainedBytes &+ identifierMap.retainedBytes &+ jsValueMap.retainedBytes &+ stringMap.retainedBytes
            &+ destructuringErrorMessages.retainedBytes
            &+ parentTDZAnswers.retainedBytes
            &+ spareTDZMapsRetainedBytes &+ spareSwitchClausesRetainedBytes
            &+ registerLists.retainedBytes &+ spreadBitLists.retainedBytes &+ expressionLists.retainedBytes
            &+ jumpTableLists.retainedBytes &+ identifierLists.retainedBytes &+ identifierRegisterLists.retainedBytes
            &+ tdzLinkLists.retainedBytes &+ tdzLevelLists.retainedBytes
    }

    private var spareSwitchClausesRetainedBytes: Int {
        var bytes = 0
        for position in spareSwitchClauses.indices {
            bytes &+= spareSwitchClauses[position].retainedBytes
        }
        return bytes
    }

    private var spareTDZMapsRetainedBytes: Int {
        var bytes = 0
        for position in spareTDZMaps.indices {
            bytes &+= spareTDZMaps[position].retainedBytes
        }
        return bytes
    }
}

// Emptied lists of one element type, lent to a construct's locals and taken back, as spareSwitchClauses: a construct
// nested in another (a call in a call's arguments) takes a list of its own, so the pool holds as many as the deepest
// nesting so far, and a generator after the first allocates none (the C++ locals' inline capacity, without a tier).
struct GeneratorListPool<Element>: ~Copyable {
    private var spare = UniqueArray<UniqueArray<Element>>()

    init() {}

    mutating func take() -> UniqueArray<Element> {
        spare.isEmpty ? UniqueArray() : spare.removeLast()
    }

    // Empties the list, keeping its storage, and leaves an empty unallocated list in its place.
    mutating func give(_ list: inout UniqueArray<Element>) {
        list.removeAll()
        var given = UniqueArray<Element>()
        swap(&given, &list)
        spare.append(given)
    }

    // Allocated storage, so the sum cannot overflow.
    var retainedBytes: Int {
        var bytes = spare.capacity &* MemoryLayout<UniqueArray<Element>>.stride
        for position in spare.indices {
            bytes &+= spare[position].capacity &* MemoryLayout<Element>.stride
        }
        return bytes
    }
}

extension GeneratorListPool: Sendable where Element: Sendable {}

// A switch's clause labels and clause expressions, in clause order, as the C++ CaseBlockNode's two Vectors.
struct SwitchClauses: ~Copyable, Sendable {
    var labels = UniqueArray<Label>()
    var expressions = UniqueArray<ExprID>()

    // Allocated storage, so the sum cannot overflow.
    var retainedBytes: Int {
        labels.capacity &* MemoryLayout<Label>.stride &+ expressions.capacity &* MemoryLayout<ExprID>.stride
    }
}

// The generator reads the parse's arena (Ref, a borrow) and its root cell's scratch (MutableRef) where they lie, for no
// longer than the generate entry lends them: neither is moved into the generator and back.
struct BytecodeGenerator: ~Copyable, ~Escapable {
    typealias Body = (inout BytecodeGenerator, inout GeneratorContext) -> Void

    enum ExistingVariableMode: UInt8 {
        case verifyExisting
        case ignoreExisting
    }

    enum PropertyDescriptorOption: UInt32 {
        case propertyConfigurable = 1
        case propertyWritable = 2
        case propertyEnumerable = 4
    }

    enum ScopeType: UInt8 {
        case catchScope
        case catchScopeWithSimpleParameter
        case letConstScope
        case functionNameScope
        case classScope
    }

    enum TDZCheckOptimization: UInt8 {
        case optimize
        case doNotOptimize
    }

    enum NestedScopeType: UInt8 {
        case isNested
        case isNotNested
    }

    enum TDZRequirement: UInt8 {
        case underTDZ
        case notUnderTDZ
    }

    enum ScopeRegisterType: UInt8 {
        case `var`
        case block
    }

    enum TDZNecessityLevel: UInt8 {
        case notNeeded
        case optimize
        case doNotOptimize
    }

    enum FunctionVariableType: UInt8 {
        case normalFunctionVariable
        case topLevelFunctionVariable
    }

    // The map is keyed by the uniqued string. An entry holds no identifier, so the map is copied, grown and destroyed
    // without a reference count: it names the position of its identifier in the stack entry's `names`, which the TDZ
    // link the map becomes reads.
    struct TDZMapEntry {
        let namePosition: Int32
        var level: TDZNecessityLevel
    }
    typealias TDZMap = GeneratorMap<IdentifierKey, TDZMapEntry>

    // Noncopyable with its map; a popped entry's map is kept, emptied, for the next push (GeneratorScratch.spareTDZMaps).
    struct TDZStackEntry: ~Copyable {
        var map: TDZMap
        // The scope's entries as pushed, shared with the caller's array rather than copied name by name.
        let names: [(identifier: JSC.Identifier, bits: VariableEnvironmentEntryBits)]
        var link: JSC.JSGenTDZLink
    }

    // What a walk between preserveTDZStack and restoreTDZStack may change, which pushes and pops as many entries as it
    // pushes: each entry's link and its map's levels, in stack order.
    // Noncopyable: its lists have one owner. They are lent by the scratch's pools (GeneratorScratch.tdzLinkLists,
    // tdzLevelLists) and given back by the pattern that preserved them.
    struct PreservedTDZStack: ~Copyable {
        var links: UniqueArray<JSC.JSGenTDZLink>
        var levels: UniqueArray<TDZNecessityLevel>
    }

    struct LexicalScopeStackEntry {
        var symbolTable: JSC.JSGenSymbolTable
        var scope: RegisterID?
        var isWithScope: Bool
        var symbolTableConstantIndex: Int32
    }

    struct FunctionToInitialize {
        let metadata: FunctionMetadataHandle
        let type: FunctionVariableType
    }

    struct AsyncFuncParametersTryCatchInfo {
        var catchStartLabel: Label?
        var thrownValue: RegisterID?
    }

    struct CatchEntry {
        let tryData: TryDataID
        let exceptionRegister: JSC.VirtualRegister
        let thrownValueRegister: JSC.VirtualRegister
        let completionTypeRegister: JSC.VirtualRegister
    }

    struct BigIntKey: Hashable, GeneratorMapKey {
        let identifier: IdentifierKey
        let radix: UInt8
        let sign: Bool

        var hashBits: UInt64 { UInt64(identifier.address) ^ ((UInt64(radix) << 1 | (sign ? 1 : 0)) &* 0xFF51_AFD7_ED55_8CCD) }
    }

    struct LinkTimeConstantKey: Hashable, GeneratorMapKey {
        let rawValue: Int32

        var hashBits: UInt64 { UInt64(UInt32(bitPattern: rawValue)) }
    }

    struct ConstantKey: Hashable, GeneratorMapKey {
        let encodedValue: UInt64
        let representation: JSC.SourceCodeRepresentation

        var hashBits: UInt64 { encodedValue ^ (UInt64(representation.rawValue) &* 0xFF51_AFD7_ED55_8CCD) }
    }

    static let currentLexicalScopeIndex: Int32 = -2
    static let outermostLexicalScopeIndex: Int32 = -1
    static let maxPrivateNameRegisters = 16

    // MARK: State

    // The instruction stream's labels and last instruction (m_labels, m_lastOpcodeID, m_lastInstruction); the stream
    // itself is the context's.
    var sink = GeneratorInstructionSink()
    // The tables of plain values, kept from one generator to the next (GeneratorScratch): the callee locals,
    // parameters and constant pool registers, the label scopes, the constant maps. It holds the sink's labels only
    // before init swaps them in and after `finish()` swaps them back.
    var scratch: MutableRef<GeneratorScratch>

    // The parse's nodes, in the root's cell, borrowed for the generator's life: it only reads them.
    let arena: Ref<ASTArena>
    let scopeNode: ScopeNode
    let codeBlock: CodeBlockTraits
    let codeType: JSC.CodeType
    let codeGenerationMode: CodeGenerationMode
    let options: JSC.JSGenOptions

    var outOfMemoryDuringConstruction = false

    var cachedParentTDZ = JSC.JSGenTDZLink()
    // The parameter names of the generator or async function this generator's body is wrapped in; empty for any
    // other code block (the C++ Optional's nullopt: both match no name). Keyed once, when the generator is made, so a
    // lookup takes no reference.
    let generatorOrAsyncWrapperFunctionParameterNames: UniqueArray<IdentifierKey>
    var varScopeLexicalScopeStackIndex: Int?

    // Some of these objects keep pointers to one another. They are arranged
    // to ensure a sane destruction order that avoids references to freed memory.
    let ignoredResultRegister: RegisterID
    // Returns the register storing "this"
    let thisRegister: RegisterID
    let calleeRegister: RegisterID
    var scopeRegister: RegisterID?
    // This may not be set. Only Eval and Module will configure this register.
    var topLevelScopeRegister: RegisterID?
    var argumentsRegister: RegisterID?
    var lexicalEnvironmentRegister: RegisterID?
    var generatorRegister: RegisterID?
    var emptyValueRegister: RegisterID?
    var newTargetRegister: RegisterID?
    var arrowFunctionContextLexicalEnvironmentRegister: RegisterID?
    var promiseRegister: RegisterID?

    var currentFinallyContext: FinallyContextID?

    var finallyDepth: UInt32 = 0
    var localScopeDepthValue: UInt32 = 0
    var localScopeCount: UInt32 = 0

    var yieldPoints: UInt32 = 0
    var needsGeneratorification = false

    var generatorFrameSymbolTable = JSC.JSGenSymbolTable()

    var needToInitializeArguments = false
    var restParameter: PatternID?

    var asyncFuncParametersTryCatchInfo: AsyncFuncParametersTryCatchInfo?

    var nextConstantOffset: Int32 = 0
    // The code block's numCalleeLocals, as newRegister last stored it.
    var numCalleeLocals: Int
    // numCalleeLocals once newRegister has rounded it up to the stack alignment, -1 before: a local count at most this
    // needs no new count, so newRegister skips the rounding.
    private var alignedNumCalleeLocals = -1

    // Constant pool (the maps and the identifier keys are the scratch's)
    // The identifier addConstant last returned: a name is often used several times in a row (a.x = a.x + 1).
    var lastIdentifierConstant: (key: IdentifierKey, index: UInt32)?

    // What the generator learns about the parse's nodes, kept here rather than written into them: the generator only
    // reads the arena. Each is filled before it is read for the same node, and a node emitted again (a finally block)
    // fills it again with the same nodes.
    // The unsigned right shifts a uint32 comparison reads as int32s, so their results are not made unsigned (the C++
    // BinaryOpNode's setShouldToUnsignedResult(false)).
    var unsignedResultOmitted = GeneratorMap<ExprID, Void>()
    // The accessors of an object literal or class that a later one of the same name and kind replaces (the C++
    // PropertyNode's setIsOverriddenByDuplicate()).
    var overriddenByDuplicate = GeneratorMap<ClassElementID, Void>()

    var defaultAllowCallIgnoreResultOptimization = false
    var usesExceptions = false
    var expressionTooDeep = false
    let isBuiltinFunction: Bool
    let isBuiltinDefaultClassConstructor: Bool
    var usesSloppyEval = false
    private(set) var allowTailCallOptimization = false
    var allowCallIgnoreResultOptimization = false
    var needsToUpdateArrowFunctionContext = false
    var needsArguments = false
    private(set) var ecmaMode: JSC.ECMAMode
    private(set) var derivedContextType = JSC.DerivedContextType.None

    var lastDebugHook = (position: JSC.JSTextPosition(), type: JSC.DidExecuteProgram)

    @_lifetime(copy arenaRef, copy scratchRef)
    init(
        arena arenaRef: Ref<ASTArena>,
        scratch scratchRef: consuming MutableRef<GeneratorScratch>,
        scopeNode: ScopeNode,
        codeBlock: CodeBlockTraits,
        codeType: JSC.CodeType,
        codeGenerationMode: CodeGenerationMode,
        generatorOrAsyncWrapperFunctionParameterNames: consuming UniqueArray<IdentifierKey>,
        in context: inout GeneratorContext
    ) {
        self.arena = arenaRef
        self.scratch = scratchRef
        self.scopeNode = scopeNode
        self.codeBlock = codeBlock
        self.codeType = codeType
        self.codeGenerationMode = codeGenerationMode
        self.generatorOrAsyncWrapperFunctionParameterNames = generatorOrAsyncWrapperFunctionParameterNames
        options = context.options()
        numCalleeLocals = Int(context.numCalleeLocals())
        ignoredResultRegister = RegisterID(.ignoredResult, JSC.VirtualRegister())
        thisRegister = RegisterID(.this, JSC.virtualRegisterForArgumentIncludingThis(0, 0))
        calleeRegister = RegisterID(.callee, JSC.VirtualRegister(JSC.CallFrameSlot.callee))
        isBuiltinFunction = codeType == JSC.FunctionCode && codeBlock.isBuiltinFunction
        isBuiltinDefaultClassConstructor = codeBlock.isBuiltinDefaultClassConstructor
        ecmaMode = scopeNode.isStrictMode ? .strict() : .sloppy()
        derivedContextType = codeBlock.derivedContextType
        usesSloppyEval = scopeNode.usesEval && !scopeNode.isStrictMode
        needsToUpdateArrowFunctionContext = scopeNode.usesArrowFunction || scopeNode.usesEval
        switch scopeNode.kind {
        case .program:
            usesSloppyEval = false
            derivedContextType = .None
        case .function:
            defaultAllowCallIgnoreResultOptimization = true
            // FIXME: We should be able to have tail call elimination with the profiler
            // enabled. This is currently not possible because the profiler expects
            // op_will_call / op_did_call pairs before and after a call, which are not
            // compatible with tail calls (we have no way of emitting op_did_call).
            // https://bugs.webkit.org/show_bug.cgi?id=148819
            //
            // Note that we intentionally enable tail call for naked constructors since it does not have special code for "return".
            //
            // Generator, async function, and async generator bodies hold no tail positions at all
            // (IsInTailPosition steps 4 to 7): their "return" is not a plain return. An async generator
            // awaits the returned value, and a tail call would jump over that await.
            allowTailCallOptimization =
                options.useTailCalls && !codeBlock.isConstructor && codeBlock.constructorKind == .None
                && scopeNode.isStrictMode && !JSC.isGeneratorOrAsyncFunctionBodyParseMode(codeBlock.parseMode)
        case .eval:
            break
        case .moduleProgram:
            defaultAllowCallIgnoreResultOptimization = true
            usesSloppyEval = false
            ecmaMode = .strict()
            derivedContextType = .None
        }
        allowCallIgnoreResultOptimization = defaultAllowCallIgnoreResultOptimization

        // Every function uses these from its first statements: start them with room instead of growing them from
        // empty (capacity 1, 2, 4, 8, a reallocation and a copy each). The callee-save space alone takes the first
        // locals. A reused scratch has the room already; its labels go to the sink first.
        swap(&sink.labels, &self.scratch.value.labels)
        scratch.value.registers.reserveCapacity(locals: 32, constants: 16)
        sink.labels.reserveCapacity(labels: 16, jumps: 16)
        scratch.value.identifierMap.reserveCapacity(8)
        scratch.value.jsValueMap.reserveCapacity(8)

        switch scopeNode.kind {
        case .program: initializeProgram(in: &context)
        case .function(let function): initializeFunction(function, in: &context)
        case .eval: initializeEval(in: &context)
        case .moduleProgram: initializeModuleProgram(in: &context)
        }
    }

    // The sink's labels go back to the scratch, which the root's cell keeps for its next generator.
    mutating func finish() {
        swap(&sink.labels, &scratch.value.labels)
    }

    // MARK: Code block and scope node traits

    var isConstructor: Bool { codeBlock.isConstructor }
    var usesEval: Bool { scopeNode.usesEval }
    var isFunctionNode: Bool { if case .function = scopeNode.kind { true } else { false } }
    var hasShadowsArgumentsCodeFeature: Bool { scopeNode.hasShadowsArgumentsFeature }
    var isAsyncFunctionWithoutAwait: Bool { scopeNode.isAsyncFunctionWithoutAwait }
    var lexicallyScopedFeatures: JSC.LexicallyScopedFeatures { scopeNode.lexicallyScopedFeatures }
    var privateBrandRequirement: JSC.PrivateBrandRequirement { codeBlock.privateBrandRequirement }
    var constructorKind: JSC.ConstructorKind { codeBlock.constructorKind }
    var superBinding: JSC.SuperBinding { codeBlock.superBinding }
    var scriptMode: JSC.JSParserScriptMode { codeBlock.scriptMode }
    var needsClassFieldInitializer: JSC.NeedsClassFieldInitializer { codeBlock.needsClassFieldInitializer }
    var parseMode: JSC.SourceParseMode { codeBlock.parseMode }

    var shouldBeConcernedWithCompletionValue: Bool { !defaultAllowCallIgnoreResultOptimization }

    var shouldEmitDebugHooks: Bool { codeGenerationMode.contains(.debugger) && !isBuiltinFunction }
    var shouldEmitTypeProfilerHooks: Bool { codeGenerationMode.contains(.typeProfiler) }
    var shouldEmitControlFlowProfilerHooks: Bool { codeGenerationMode.contains(.controlFlowProfiler) }

    var lastOpcodeID: OpcodeID { sink.lastOpcodeID }

    var isDerivedConstructorContext: Bool { derivedContextType == .DerivedConstructorContext }
    var isDerivedClassContext: Bool { derivedContextType == .DerivedMethodContext }

    var hasFinallyScopes: Bool { currentFinallyContext != nil }

    // MARK: Registers

    var newTarget: RegisterID {
        guard let newTargetRegister else { preconditionFailure("no new.target register") }
        return newTargetRegister
    }

    var generatorValueRegister: RegisterID { generatorArgument(.Value) }
    var generatorResumeModeRegister: RegisterID { generatorArgument(.ResumeMode) }
    var generatorFrameRegister: RegisterID { generatorArgument(.Frame) }

    func generatorArgument(_ argument: JSC.JSGenGeneratorArgument) -> RegisterID {
        let index = Int(argument.rawValue)
        return scratch.value.registers.argument(index, JSC.virtualRegisterForArgumentIncludingThis(Int32(index), 0))
    }

    // Functions for handling of dst register
    var ignoredResult: RegisterID { ignoredResultRegister }

    // The code block's callee locals grow to the local count rounded up to the stack alignment. The generator keeps
    // the value it last stored (only it stores it), so the code block is written, and the store read back, only when
    // the value changes, not for every register.
    //
    // Once rounded, the count stays a multiple of the alignment, so a local count at most it rounds to it again: the
    // rounding (a division and its traps) is skipped then. The count the generator starts with may be unaligned, so
    // the first register rounds it.
    mutating func newRegister(
        isTemporary: Bool = false,
        retained: Bool = false,
        in context: inout GeneratorContext
    ) -> RegisterID {
        let result = scratch.value.registers.newLocal(isTemporary: isTemporary, retained: retained)
        let localCount = scratch.value.registers.localCount
        if localCount <= alignedNumCalleeLocals {
            assert(alignedNumCalleeLocals == numCalleeLocals)
            assert(numCalleeLocals % Int(JSC.stackAlignmentRegisters()) == 0)
            return result
        }
        let alignment = Int(JSC.stackAlignmentRegisters())
        let needed = (max(numCalleeLocals, localCount) + alignment - 1) / alignment * alignment
        if needed != numCalleeLocals {
            numCalleeLocals = needed
            context.setNumCalleeLocals(UInt32(needed))
            // The code block keeps the count in a bit field: it must hold it.
            precondition(needed == Int(context.numCalleeLocals()))
        }
        alignedNumCalleeLocals = needed
        return result
    }

    // Returns the next available temporary register. Registers returned by
    // newTemporary require a modified form of reference counting: any
    // register with a refcount of 0 is considered "available", meaning that
    // the next instruction may overwrite it.
    mutating func newTemporary(in context: inout GeneratorContext) -> RegisterID {
        reclaimFreeRegisters()

        return newRegister(isTemporary: true, in: &context)
    }

    // A new temporary holding one reference, which the caller releases (`scratch.registers.releaseUse`): the same
    // register and count as `newTemporary` followed by `retainUse`, without reading back the slot just appended.
    mutating func newRetainedTemporary(in context: inout GeneratorContext) -> RegisterID {
        reclaimFreeRegisters()

        return newRegister(isTemporary: true, retained: true, in: &context)
    }

    mutating func newTemporaries(_ count: Int, in context: inout GeneratorContext, _ body: (RegisterID) -> Void) {
        reclaimFreeRegisters()
        for _ in 0..<count {
            body(newRegister(isTemporary: true, in: &context))
        }
    }

    // Adds an anonymous local var slot. To give this slot a name, add it to symbolTable().
    mutating func addVar(in context: inout GeneratorContext) -> RegisterID {
        let numVars = context.numVars()
        context.setNumVars(numVars + 1)
        let result = newRegister(in: &context)
        assert(result.virtualRegister.toLocal() == Int32(numVars))
        // We should never free this slot.
        scratch.value.registers.retainUse(result)
        return result
    }

    // Returns a place to write intermediate values of an operation
    // which reuses dst if it is safe to do so.
    mutating func tempDestination(_ dst: RegisterID?, in context: inout GeneratorContext) -> RegisterID {
        if let dst, !dst.isIgnoredResult, scratch.value.registers.isTemporary(dst) {
            return dst
        }
        return newTemporary(in: &context)
    }

    // Returns the place to write the final output of an operation.
    mutating func finalDestination(
        _ originalDst: RegisterID?,
        _ tempDst: RegisterID? = nil,
        in context: inout GeneratorContext
    ) -> RegisterID {
        if let originalDst, !originalDst.isIgnoredResult {
            return originalDst
        }
        assert(!tempDst.isIgnoredResult)
        if let tempDst, scratch.value.registers.isTemporary(tempDst) {
            return tempDst
        }
        return newTemporary(in: &context)
    }

    mutating func destinationForAssignResult(_ dst: RegisterID?, in context: inout GeneratorContext) -> RegisterID? {
        guard let dst, !dst.isIgnoredResult else {
            return nil
        }
        return scratch.value.registers.isTemporary(dst) ? dst : newTemporary(in: &context)
    }

    // Moves src to dst if dst is not null and is different from src, otherwise just returns src.
    @discardableResult
    mutating func move(_ dst: RegisterID?, _ src: RegisterID, in context: inout GeneratorContext) -> RegisterID? {
        if dst.isIgnoredResult {
            return nil
        }
        guard let dst, dst != src else {
            return src
        }
        return emitMove(dst, src, in: &context)
    }

    // registerFor
    func register(for virtualRegister: JSC.VirtualRegister) -> RegisterID {
        if virtualRegister.isLocal() {
            return scratch.value.registers.local(Int(virtualRegister.toLocal()))
        }

        if virtualRegister.offset() == JSC.CallFrameSlot.callee.rawValue {
            return calleeRegister
        }

        assert(scratch.value.registers.argumentCount > 0)
        return scratch.value.registers.argument(Int(virtualRegister.toArgument()), virtualRegister)
    }

    // Hands an ignored-result destination on unchanged after the static property analyzer forgets it.
    mutating func kill(_ dst: RegisterID, in context: inout GeneratorContext) -> RegisterID {
        scratch.value.staticPropertyAnalyzer.kill(dst, sink: &sink, context: &context)
        return dst
    }

    mutating func reclaimFreeRegisters() {
        scratch.value.registers.reclaimFreeRegisters()
    }

    // MARK: Labels

    mutating func newLabel() -> Label {
        // Allocate new label ID.
        sink.labels.newLabel()
    }

    mutating func newEmittedLabel(in context: inout GeneratorContext) -> Label {
        let label = newLabel()
        emitLabel(label, in: &context)
        return label
    }

    mutating func emitLabel(_ label: Label, in context: inout GeneratorContext) {
        invalidateLoadedPrivateNames()
        sink.place(label, context: &context)
    }

    mutating func newLabelScope(_ kind: LabelScope.Kind, name: IdentifierKey? = nil) -> LabelScope {
        scratch.value.labelScopes.newLabelScope(kind, name: name, scopeDepth: Int32(labelScopeDepth), labels: &sink.labels)
    }

    mutating func breakTarget(_ name: IdentifierKey?) -> LabelScope? {
        scratch.value.labelScopes.breakTarget(named: name, labels: &sink.labels)
    }

    mutating func continueTarget(_ name: IdentifierKey?) -> LabelScope? {
        scratch.value.labelScopes.continueTarget(named: name, labels: &sink.labels)
    }

    // MARK: The instruction stream

    var canDoPeepholeOptimization: Bool { sink.canDoPeepholeOptimization }

    mutating func disablePeepholeOptimization() { sink.disablePeepholeOptimization() }

    func instructionCount(in context: inout GeneratorContext) -> Int {
        sink.instructionPosition(in: &context)
    }

    mutating func addMetadata(for opcodeID: OpcodeID, in context: inout GeneratorContext) -> UInt32 {
        sink.addMetadata(for: opcodeID, in: &context)
    }

    mutating func nextValueProfileIndex(in context: inout GeneratorContext) -> UInt32 {
        context.addValueProfile()
    }

    mutating func setUsesCheckpoints(in context: inout GeneratorContext) {
        sink.setUsesCheckpoints(in: &context)
    }

    mutating func rewind(in context: inout GeneratorContext) {
        sink.rewind(context: &context)
    }

    // Emits over the instruction at `offset`, a wide `opcodeID` of `length` operands, and fills the rest of it with
    // narrow op_nop.
    mutating func overwriteInstruction(
        at offset: UInt32,
        _ opcodeID: OpcodeID,
        length: Int,
        in context: inout GeneratorContext,
        _ emit: (inout OverwritingInstructionSink, inout GeneratorContext) -> Void
    ) {
        let size = sink.instructionSize(at: Int(offset), ofInstruction: opcodeID, in: &context)
        assert(size == .wide32)
        let end = Int(offset) + size.firstOperandOffset + length * size.rawValue

        disablePeepholeOptimization()
        var overwritingSink = OverwritingInstructionSink(base: exchange(&sink, with: GeneratorInstructionSink()), at: Int(offset))
        emit(&overwritingSink, &context)

        // 4. nop out the remaining bytes
        while overwritingSink.cursor < end {
            OpNop.emit(into: &overwritingSink, context: &context, size: .narrow)
        }
        sink = overwritingSink.finish(in: &context)
    }

    // MARK: Emitting nodes

    mutating func emitNode(_ dst: RegisterID?, _ node: StmtID, in context: inout GeneratorContext) {
        let savedTailCall = exchange(&allowTailCallOptimization, with: false)
        let savedIgnoreResult = exchange(&allowCallIgnoreResultOptimization, with: false)
        defer {
            allowTailCallOptimization = savedTailCall
            allowCallIgnoreResultOptimization = savedIgnoreResult
        }
        emitNodeInTailPosition(dst, node, in: &context)
    }

    mutating func emitNode(_ node: StmtID, in context: inout GeneratorContext) {
        emitNode(nil, node, in: &context)
    }

    mutating func emitNodeInIgnoreResultPosition(_ node: StmtID, in context: inout GeneratorContext) {
        let savedTailCall = exchange(&allowTailCallOptimization, with: false)
        // Revert it to default value.
        let savedIgnoreResult = exchange(&allowCallIgnoreResultOptimization, with: defaultAllowCallIgnoreResultOptimization)
        defer {
            allowTailCallOptimization = savedTailCall
            allowCallIgnoreResultOptimization = savedIgnoreResult
        }
        emitNodeInTailPosition(ignoredResult, node, in: &context)
    }

    mutating func emitNodeInTailPosition(_ dst: RegisterID?, _ node: StmtID, in context: inout GeneratorContext) {
        // Node::emitCode assumes that dst, if provided, is either a local or a referenced temporary.
        assert(
            dst.map { $0 == ignoredResult || !scratch.value.registers.isTemporary($0) || scratch.value.registers.refCount(of: $0) != 0 }
                ?? true
        )
        guard context.isSafeToRecurse() else {
            emitThrowExpressionTooDeepException(in: &context)
            return
        }
        if arena.value[node].header.needsDebugHook {
            emitDebugHook(node, in: &context)
        }
        emitBytecode(node, dst, in: &context)
    }

    mutating func emitNodeInTailPosition(_ node: StmtID, in context: inout GeneratorContext) {
        emitNodeInTailPosition(nil, node, in: &context)
    }

    @discardableResult
    mutating func emitNode(_ dst: RegisterID?, _ node: ExprID, in context: inout GeneratorContext) -> RegisterID? {
        let savedTailCall = exchange(&allowTailCallOptimization, with: false)
        let savedIgnoreResult = exchange(&allowCallIgnoreResultOptimization, with: false)
        defer {
            allowTailCallOptimization = savedTailCall
            allowCallIgnoreResultOptimization = savedIgnoreResult
        }
        return emitNodeInTailPosition(dst, node, in: &context)
    }

    @discardableResult
    mutating func emitNode(_ node: ExprID, in context: inout GeneratorContext) -> RegisterID? {
        emitNode(nil, node, in: &context)
    }

    // emitNode(node) for ExpressionNode::emitBytecodeInConditionContext, with emitNodeInTailPosition's steps written out
    // so that the condition-context dispatch calls the expression dispatch itself, not the out-of-line emitNode. Its one
    // caller is emitExpressionBytecodeInConditionContext, which the condition-context dispatch inlines; a call here would
    // put the wrapper's frame back.
    @inline(__always)
    mutating func emitNodeForConditionContext(_ node: ExprID, in context: inout GeneratorContext) -> RegisterID? {
        let savedTailCall = exchange(&allowTailCallOptimization, with: false)
        let savedIgnoreResult = exchange(&allowCallIgnoreResultOptimization, with: false)
        defer {
            allowTailCallOptimization = savedTailCall
            allowCallIgnoreResultOptimization = savedIgnoreResult
        }
        guard context.isSafeToRecurse() else {
            return emitThrowExpressionTooDeepException(in: &context)
        }
        if arena.value[node].needsDebugHook {
            emitDebugHook(node, in: &context)
        }
        return emitBytecode(node, nil, in: &context)
    }

    mutating func emitNodeInTailPositionFromReturnNode(
        _ dst: RegisterID?,
        _ node: ExprID,
        in context: inout GeneratorContext
    ) -> RegisterID? {
        let savedIgnoreResult = exchange(&allowCallIgnoreResultOptimization, with: false)
        defer { allowCallIgnoreResultOptimization = savedIgnoreResult }
        return emitNodeInTailPosition(dst, node, in: &context)
    }

    mutating func emitNodeInTailPositionFromExprStatementNode(
        _ dst: RegisterID?,
        _ node: ExprID,
        in context: inout GeneratorContext
    ) -> RegisterID? {
        let savedTailCall = exchange(&allowTailCallOptimization, with: false)
        defer { allowTailCallOptimization = savedTailCall }
        return emitNodeInTailPosition(dst, node, in: &context)
    }

    @discardableResult
    mutating func emitNodeInIgnoreResultPosition(_ node: ExprID, in context: inout GeneratorContext) -> RegisterID? {
        let savedTailCall = exchange(&allowTailCallOptimization, with: false)
        // Revert it to default value.
        let savedIgnoreResult = exchange(&allowCallIgnoreResultOptimization, with: defaultAllowCallIgnoreResultOptimization)
        defer {
            allowTailCallOptimization = savedTailCall
            allowCallIgnoreResultOptimization = savedIgnoreResult
        }
        return emitNodeInTailPosition(ignoredResult, node, in: &context)
    }

    // FIXME: With mandatory tail calls, this wrapper and emitNodeForConditionContext could branch to emitBytecode
    // with no frame of their own.
    @discardableResult
    mutating func emitNodeInTailPosition(_ dst: RegisterID?, _ node: ExprID, in context: inout GeneratorContext) -> RegisterID? {
        assertIsUsableDestination(dst)
        guard context.isSafeToRecurse() else {
            return emitThrowExpressionTooDeepException(in: &context)
        }
        emitDebugHookIfNeeded(node, in: &context)
        return emitBytecode(node, dst, in: &context)
    }

    // Node::emitCode assumes that dst, if provided, is either a local or a referenced temporary. Checked in a frame of
    // its own, as is the debug hook's node read below: an unoptimized build keeps their temporaries on the stack, and
    // in emitNodeInTailPosition they would stay there at every level of a nested expression.
    mutating func assertIsUsableDestination(_ dst: RegisterID?) {
        assert(
            dst.map { $0 == ignoredResult || !scratch.value.registers.isTemporary($0) || scratch.value.registers.refCount(of: $0) != 0 }
                ?? true
        )
    }

    mutating func emitDebugHookIfNeeded(_ node: ExprID, in context: inout GeneratorContext) {
        if arena.value[node].needsDebugHook {
            emitDebugHook(node, in: &context)
        }
    }

    @discardableResult
    mutating func emitNodeInTailPosition(_ node: ExprID, in context: inout GeneratorContext) -> RegisterID? {
        emitNodeInTailPosition(nil, node, in: &context)
    }

    mutating func emitDefineClassElements(
        _ node: ExprID,
        constructor: RegisterID,
        prototype: RegisterID,
        instanceElementDefinitions: inout UniqueArray<ClassElementDefinition>,
        staticElementDefinitions: inout UniqueArray<ClassElementDefinition>,
        in context: inout GeneratorContext
    ) -> RegisterID? {
        assert(scratch.value.registers.refCount(of: constructor) != 0 && scratch.value.registers.refCount(of: prototype) != 0)
        guard context.isSafeToRecurse() else {
            return emitThrowExpressionTooDeepException(in: &context)
        }
        if arena.value[node].needsDebugHook {
            emitDebugHook(node, in: &context)
        }
        return emitClassElementsBytecode(
            node,
            constructor: constructor,
            prototype: prototype,
            instanceElementDefinitions: &instanceElementDefinitions,
            staticElementDefinitions: &staticElementDefinitions,
            in: &context
        )
    }

    @discardableResult
    mutating func emitNodeForProperty(_ dst: RegisterID?, _ node: ExprID, in context: inout GeneratorContext) -> RegisterID? {
        if case .string(let value) = arena.value[node].kind,
            let index = Optional(fromCxx: context.parseIndex(identifier(value, in: &context)))
        {
            return emitLoad(dst, GeneratorContext.encodedNumber(index), in: &context)
        }
        return emitNode(dst, node, in: &context)
    }

    @discardableResult
    mutating func emitNodeForProperty(_ node: ExprID, in context: inout GeneratorContext) -> RegisterID? {
        emitNodeForProperty(nil, node, in: &context)
    }

    mutating func emitExpressionInfo(
        divot: JSC.JSTextPosition,
        divotStart: JSC.JSTextPosition,
        divotEnd: JSC.JSTextPosition,
        in context: inout GeneratorContext
    ) {
        assert(Bool(fromCxx: divot) && Bool(fromCxx: divotStart) && Bool(fromCxx: divotEnd))
        assert(divot.offset >= divotStart.offset)
        assert(divotEnd.offset >= divot.offset)

        // Don't emit expression info if the data could cause us to crash later.
        // In this case we'll just use the wrong info for an error message, not crash.
        guard Bool(fromCxx: divot), Bool(fromCxx: divotStart), Bool(fromCxx: divotEnd) else {
            return
        }

        if isBuiltinFunction {
            return
        }

        let sourceOffset = Int32(bitPattern: scopeNode.source.start)

        let divotOffset = UInt32(bitPattern: divot.offset &- sourceOffset)
        let startOffset = UInt32(bitPattern: divot.offset &- divotStart.offset)
        let endOffset = UInt32(bitPattern: divotEnd.offset &- divot.offset)

        let instructionOffset = UInt32(instructionCount(in: &context))
        context.addExpressionInfo(instructionOffset, divotOffset, startOffset, endOffset)
    }

    func leftHandSideNeedsCopy(rightHasAssignments: Bool, rightIsPure: Bool) -> Bool {
        (codeType != JSC.FunctionCode || rightHasAssignments) && !rightIsPure
    }

    func leftHandSideNeedsCopy(_ leftHandSide: ExprID, rightHasAssignments: Bool, rightIsPure: Bool) -> Bool {
        // Reading |this| checks that it is bound, and super() throws instead of rebinding it, so it cannot change afterwards.
        if leftHandSide.kind(in: arena.value.expressions).isThisNode {
            return false
        }
        return leftHandSideNeedsCopy(rightHasAssignments: rightHasAssignments, rightIsPure: rightIsPure)
    }

    // The returned register holds a reference the caller releases.
    mutating func emitNodeForLeftHandSide(
        _ node: ExprID,
        rightHasAssignments: Bool,
        rightIsPure: Bool,
        in context: inout GeneratorContext
    ) -> RegisterID? {
        if leftHandSideNeedsCopy(node, rightHasAssignments: rightHasAssignments, rightIsPure: rightIsPure) {
            let dst = newRetainedTemporary(in: &context)
            emitNode(dst, node, in: &context)
            return dst
        }

        return retain(emitNode(node, in: &context))
    }

    // The returned register holds a reference the caller releases.
    mutating func emitNodeForLeftHandSideForProperty(
        _ node: ExprID,
        rightHasAssignments: Bool,
        rightIsPure: Bool,
        in context: inout GeneratorContext
    ) -> RegisterID? {
        if leftHandSideNeedsCopy(node, rightHasAssignments: rightHasAssignments, rightIsPure: rightIsPure) {
            let dst = newRetainedTemporary(in: &context)
            emitNodeForProperty(dst, node, in: &context)
            return dst
        }

        let result = emitNodeForProperty(node, in: &context)
        if let result { scratch.value.registers.retainUse(result) }
        return result
    }

    // `arguments.length`, from the base and property of the dot access the caller has already read. The generator's
    // stored state comes first, then the property's name (one compare, which fails for almost every access, as the
    // C++ `m_ident == length` does), and the base's node last. Asking for a key numbers nothing, so the order is free.
    mutating func shouldGetArgumentsDotLengthFast(
        base: ExprID,
        property: JSC.JSParseIdentifier,
        in context: inout GeneratorContext
    ) -> Bool {
        guard isFunctionNode,
            !needsArguments,
            !hasShadowsArgumentsCodeFeature,
            !JSC.isArrowFunctionParseMode(parseMode),
            !JSC.isGeneratorOrAsyncFunctionBodyParseMode(parseMode),
            key(of: property, in: &context) == key(.length, in: &context),
            case .resolve(let resolve) = arena.value[base].kind
        else { return false }
        return key(of: resolve.identifier, in: &context) == key(.arguments, in: &context)
    }

    // MARK: Equality, unary and binary ops

    mutating func emitEqualityOp(
        _ opcodeID: OpcodeID,
        dst: RegisterID,
        _ src1: RegisterID,
        _ src2: RegisterID,
        in context: inout GeneratorContext
    ) -> RegisterID {
        precondition(opcodeID == .eq || opcodeID == .stricteq)
        if !emitEqualityOpImpl(dst, src1, src2, in: &context) {
            if opcodeID == .eq {
                OpEq.emit(into: &sink, context: &context, dst: dst.virtualRegister, lhs: src1.virtualRegister, rhs: src2.virtualRegister)
            } else {
                OpStricteq.emit(
                    into: &sink,
                    context: &context,
                    dst: dst.virtualRegister,
                    lhs: src1.virtualRegister,
                    rhs: src2.virtualRegister
                )
            }
        }
        return dst
    }

    mutating func emitIsNull(_ dst: RegisterID, _ src: RegisterID, in context: inout GeneratorContext) -> RegisterID {
        let null = addConstantValue(GeneratorContext.encodedNull(), in: &context)
        return emitEqualityOp(.stricteq, dst: dst, src, null, in: &context)
    }

    mutating func emitIsUndefined(_ dst: RegisterID, _ src: RegisterID, in context: inout GeneratorContext) -> RegisterID {
        let undefined = addConstantValue(GeneratorContext.encodedUndefined(), in: &context)
        return emitEqualityOp(.stricteq, dst: dst, src, undefined, in: &context)
    }

    mutating func emitIsGenerator(_ dst: RegisterID, _ src: RegisterID, in context: inout GeneratorContext) -> RegisterID {
        emitIsCellWithType(dst, src, JSC.JSGeneratorType, in: &context)
    }

    mutating func emitIsIteratorHelper(_ dst: RegisterID, _ src: RegisterID, in context: inout GeneratorContext) -> RegisterID {
        emitIsCellWithType(dst, src, JSC.JSIteratorHelperType, in: &context)
    }

    mutating func emitIsJSArray(_ dst: RegisterID, _ src: RegisterID, in context: inout GeneratorContext) -> RegisterID {
        emitIsCellWithType(dst, src, JSC.ArrayType, in: &context)
    }

    mutating func emitIsPromise(_ dst: RegisterID, _ src: RegisterID, in context: inout GeneratorContext) -> RegisterID {
        emitIsCellWithType(dst, src, JSC.JSPromiseType, in: &context)
    }

    mutating func emitIsProxyObject(_ dst: RegisterID, _ src: RegisterID, in context: inout GeneratorContext) -> RegisterID {
        emitIsCellWithType(dst, src, JSC.ProxyObjectType, in: &context)
    }

    mutating func emitIsRegExpObject(_ dst: RegisterID, _ src: RegisterID, in context: inout GeneratorContext) -> RegisterID {
        emitIsCellWithType(dst, src, JSC.RegExpObjectType, in: &context)
    }

    mutating func emitIsMap(_ dst: RegisterID, _ src: RegisterID, in context: inout GeneratorContext) -> RegisterID {
        emitIsCellWithType(dst, src, JSC.JSMapType, in: &context)
    }

    mutating func emitIsSet(_ dst: RegisterID, _ src: RegisterID, in context: inout GeneratorContext) -> RegisterID {
        emitIsCellWithType(dst, src, JSC.JSSetType, in: &context)
    }

    mutating func emitIsArrayIterator(_ dst: RegisterID, _ src: RegisterID, in context: inout GeneratorContext) -> RegisterID {
        emitIsCellWithType(dst, src, JSC.JSArrayIteratorType, in: &context)
    }

    mutating func emitIsWrapForValidIterator(_ dst: RegisterID, _ src: RegisterID, in context: inout GeneratorContext) -> RegisterID {
        emitIsCellWithType(dst, src, JSC.JSWrapForValidIteratorType, in: &context)
    }

    mutating func emitIsDerivedArray(_ dst: RegisterID, _ src: RegisterID, in context: inout GeneratorContext) -> RegisterID {
        emitIsCellWithType(dst, src, JSC.DerivedArrayType, in: &context)
    }

    mutating func emitIsDisposableStack(_ dst: RegisterID, _ src: RegisterID, in context: inout GeneratorContext) -> RegisterID {
        emitIsCellWithType(dst, src, JSC.DisposableStackType, in: &context)
    }

    mutating func emitIsAsyncDisposableStack(_ dst: RegisterID, _ src: RegisterID, in context: inout GeneratorContext) -> RegisterID {
        emitIsCellWithType(dst, src, JSC.AsyncDisposableStackType, in: &context)
    }

    @discardableResult
    mutating func emitLoad(_ dst: RegisterID?, _ type: CompletionType, in context: inout GeneratorContext) -> RegisterID? {
        emitLoad(dst, GeneratorContext.encodedNumber(type.rawValue), in: &context)
    }

    @discardableResult
    mutating func emitLoad(_ dst: RegisterID?, _ mode: JSC.JSGenGeneratorResumeMode, in context: inout GeneratorContext) -> RegisterID? {
        emitLoad(dst, GeneratorContext.encodedNumber(Int32(mode.rawValue)), in: &context)
    }

    mutating func loadConstant(_ type: CompletionType, in context: inout GeneratorContext) -> RegisterID {
        loadConstant(GeneratorContext.encodedNumber(type.rawValue), in: &context)
    }

    mutating func loadConstant(_ mode: JSC.JSGenGeneratorResumeMode, in context: inout GeneratorContext) -> RegisterID {
        loadConstant(GeneratorContext.encodedNumber(Int32(mode.rawValue)), in: &context)
    }

    mutating func emitDirectSetPrototypeOf(
        _ mode: InvalidPrototypeMode,
        base: RegisterID,
        prototype: RegisterID,
        divot: JSC.JSTextPosition,
        divotStart: JSC.JSTextPosition,
        divotEnd: JSC.JSTextPosition,
        in context: inout GeneratorContext
    ) -> RegisterID {
        let setPrototypeDirect = moveLinkTimeConstant(nil, mode == .throw ? .setPrototypeDirectOrThrow : .setPrototypeDirect, in: &context)
        scratch.value.registers.retainUse(setPrototypeDirect)
        defer { scratch.value.registers.releaseUse(setPrototypeDirect) }

        var args = CallArguments(&self, nil, additionalArguments: 1, in: &context)
        move(args.thisRegister, base, in: &context)
        move(args.argumentRegister(0), prototype, in: &context)

        let dst = newTemporary(in: &context)
        emitCallIgnoreResult(
            dst,
            setPrototypeDirect,
            .noExpectedFunction,
            &args,
            divot: divot,
            divotStart: divotStart,
            divotEnd: divotEnd,
            .no,
            in: &context
        )
        args.release(in: &self)
        return base
    }

    // MARK: Lexical scopes

    var currentLexicalScopeIndex: Int32 {
        scratch.value.lexicalScopeStack.isEmpty ? Self.outermostLexicalScopeIndex : Int32(scratch.value.lexicalScopeStack.count - 1)
    }

    mutating func invalidateLoadedPrivateNames() { scratch.value.loadedPrivateNames.removeAll() }

    // MARK: Strict mode and the super sampler

    // StrictModeScope
    mutating func withStrictMode<Result, Failure: Error>(
        _ body: (inout BytecodeGenerator) throws(Failure) -> Result
    ) throws(Failure) -> Result {
        let savedMode = exchange(&ecmaMode, with: .strict())
        defer { ecmaMode = savedMode }
        return try body(&self)
    }
}

// MARK: Scopes, variables and TDZ (BytecodeGeneratorScopes.swift)

extension BytecodeGenerator {
    // One per control flow scope, local or finally; it equals the label scope stack's size.
    var labelScopeDepth: Int { Int(localScopeDepth) + Int(finallyDepth) }
    var localScopeDepth: UInt32 { localScopeDepthValue }
}

// MARK: Generation and finalization (BytecodeGeneratorEntry.swift)

extension BytecodeGenerator {
    // Generates the root's bytecode and finalizes the code block: the error, valid if generation failed, and the
    // instruction count.
}
