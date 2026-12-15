// Copyright (C) 2008-2019 Apple Inc. All rights reserved.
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
//
// Copyright (C) 2019 Apple Inc. All rights reserved.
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
// THIS SOFTWARE IS PROVIDED BY APPLE INC. ``AS IS'' AND ANY
// EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
// IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR
// PURPOSE ARE DISCLAIMED.  IN NO EVENT SHALL APPLE INC. OR
// CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL,
// EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO,
// PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR
// PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY
// OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
// (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
// OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.

internal import JSCSwiftBoundary

// A register the generator names in an instruction. Two registers are the same only if they are the same slot: the
// `this` register and argument 0 share a virtual register but are different registers.
struct RegisterID: Equatable {
    enum Kind: UInt8 {
        case local
        case argument
        case constant
        case this
        case callee
        case ignoredResult
        // A register made where it is used, which nothing counts references to.
        case unpooled
    }

    let kind: Kind
    fileprivate let slot: UInt32
    let index: Int32

    fileprivate init(kind: Kind, slot: Int, virtualRegister: JSC.VirtualRegister) {
        self.kind = kind
        self.slot = UInt32(slot)
        index = virtualRegister.offset()
    }

    init(_ kind: Kind, _ virtualRegister: JSC.VirtualRegister) {
        precondition(kind == .this || kind == .callee || kind == .ignoredResult || kind == .unpooled)
        self.init(kind: kind, slot: 0, virtualRegister: virtualRegister)
    }

    var virtualRegister: JSC.VirtualRegister {
        let virtualRegister = JSC.VirtualRegister(index)
        assert(virtualRegister.isValid())
        return virtualRegister
    }

    // The generator makes one register of this kind, its ignored result, so the kind alone identifies it: one byte
    // compared, where `==` compares every field against the generator's stored register.
    var isIgnoredResult: Bool { kind == .ignoredResult }

    // The local `distance` slots below this one, a local: a call's registers are a sequential range known by its
    // highest register and its count (CallArguments).
    func localBelow(_ distance: Int) -> RegisterID {
        precondition(kind == .local && Int(slot) >= distance)
        let local = Int(slot) - distance
        return RegisterID(kind: .local, slot: local, virtualRegister: JSC.virtualRegisterForLocal(Int32(local)))
    }
}

extension Optional where Wrapped == RegisterID {
    var isIgnoredResult: Bool { self?.kind == .ignoredResult }
}

extension UniqueArray where Element: ~Copyable {
    /// Appends `element`, growing the storage in an out-of-line call when it is full.
    ///
    /// `UniqueArray.append` inlines its own reallocation (an allocation, a move of the elements and a free) into its
    /// caller, which makes a small leaf such as `RegisterPool.newLocal` save and restore all the callee-saved
    /// registers. Here the element is stored through the array's output span, which traps rather than grows when full,
    /// after `growForAppendWithoutInlinedGrowth()` has made room, so the only growth code in the caller is that call.
    @inline(always)
    mutating func appendWithoutInlinedGrowth(_ element: consuming Element) {
        if freeCapacity == 0 {
            growForAppendWithoutInlinedGrowth()
        }
        // Moved through an optional: the span's append consumes the element, which a closure cannot do to a capture.
        var pending = Optional(element)
        // swift-format-ignore: NeverForceUnwrap
        edit { $0.append(pending.take()!) }
    }

    /// Doubles the room, from one element for an array that has none: doubling 0 would leave the span full, and its
    /// append would trap.
    @inline(never)
    mutating func growForAppendWithoutInlinedGrowth() {
        reserveCapacity(Swift.max(2 * capacity, 1))
    }
}

// The generator's registers and the count of references to each. A local whose count is 0 is free: the next
// instruction may overwrite it, and the pool reuses it once every local after it is free too. Arguments and constants
// are never reused, but are counted as the locals are.
struct RegisterPool: ~Copyable {
    private struct Entry {
        var refCount: Int32 = 0
        var isTemporary = false
    }

    // The entry of a counted register, read and written in place: one test of the kind and one bounds check per
    // access, where a get followed by a set of the subscript below tests and checks twice.
    @inline(always)
    private mutating func withEntry<Result>(_ register: RegisterID, _ body: (inout Entry) -> Result) -> Result {
        let slot = Int(register.slot)
        switch register.kind {
        case .local:
            return body(&locals[slot])
        case .argument:
            return body(&arguments[slot])
        case .constant:
            return body(&constants[slot])
        case .this:
            return body(&fixed[0])
        case .callee:
            return body(&fixed[1])
        case .ignoredResult:
            return body(&fixed[2])
        case .unpooled:
            var entry = Entry()
            return body(&entry)
        }
    }

    private var locals = UniqueArray<Entry>()
    private var arguments = UniqueArray<Entry>()
    private var constants = UniqueArray<Entry>()
    private var fixed = InlineArray<3, Entry>(repeating: Entry())

    var localCount: Int { locals.count }

    // Room the generator reserves at its start, so the first registers of a function do not grow the pools one
    // reallocation at a time.
    mutating func reserveCapacity(locals localCapacity: Int, constants constantCapacity: Int) {
        locals.reserveCapacity(localCapacity)
        constants.reserveCapacity(constantCapacity)
    }

    // Empties the pool for the next generator, keeping its storage (GeneratorScratch).
    mutating func removeAll() {
        locals.removeAll()
        arguments.removeAll()
        constants.removeAll()
        fixed = InlineArray(repeating: Entry())
    }

    var retainedBytes: Int { (locals.capacity &+ arguments.capacity &+ constants.capacity) &* MemoryLayout<Entry>.stride }
    var argumentCount: Int { arguments.count }

    // A temporary is marked as it is appended, so making one reads no slot back. A local made `retained` starts with
    // one reference, which the caller releases: the slot it would otherwise retain at once was just appended and its
    // count is 0, so that retain could neither be out of bounds nor overflow.
    mutating func newLocal(isTemporary: Bool = false, retained: Bool = false) -> RegisterID {
        let slot = locals.count
        locals.appendWithoutInlinedGrowth(Entry(refCount: retained ? 1 : 0, isTemporary: isTemporary))
        return RegisterID(kind: .local, slot: slot, virtualRegister: JSC.virtualRegisterForLocal(Int32(slot)))
    }

    mutating func newArgument(_ virtualRegister: JSC.VirtualRegister) -> RegisterID {
        let slot = arguments.count
        arguments.appendWithoutInlinedGrowth(Entry())
        return RegisterID(kind: .argument, slot: slot, virtualRegister: virtualRegister)
    }

    mutating func newConstant(_ virtualRegister: JSC.VirtualRegister) -> RegisterID {
        let slot = constants.count
        constants.appendWithoutInlinedGrowth(Entry())
        return RegisterID(kind: .constant, slot: slot, virtualRegister: virtualRegister)
    }

    func local(_ local: Int) -> RegisterID {
        precondition(local < locals.count)
        return RegisterID(kind: .local, slot: local, virtualRegister: JSC.virtualRegisterForLocal(Int32(local)))
    }

    // The local `distance` slots after `first`, a local: the registers of a sequential range (an op_new_array's
    // operands) are its first and its count.
    func local(_ distance: Int, after first: RegisterID) -> RegisterID {
        precondition(first.kind == .local)
        return local(Int(first.slot) + distance)
    }

    func argument(_ argument: Int, _ virtualRegister: JSC.VirtualRegister) -> RegisterID {
        precondition(argument < arguments.count)
        return RegisterID(kind: .argument, slot: argument, virtualRegister: virtualRegister)
    }

    func constant(_ constant: Int, _ virtualRegister: JSC.VirtualRegister) -> RegisterID {
        precondition(constant < constants.count)
        return RegisterID(kind: .constant, slot: constant, virtualRegister: virtualRegister)
    }

    mutating func reclaimFreeRegisters() {
        while !locals.isEmpty, locals[locals.count - 1].refCount == 0 {
            _ = locals.removeLast()
        }
    }

    private subscript(register: RegisterID) -> Entry {
        get {
            let slot = Int(register.slot)
            switch register.kind {
            case .local:
                return locals[slot]
            case .argument:
                return arguments[slot]
            case .constant:
                return constants[slot]
            case .this:
                return fixed[0]
            case .callee:
                return fixed[1]
            case .ignoredResult:
                return fixed[2]
            case .unpooled:
                return Entry()
            }
        }
        set {
            let slot = Int(register.slot)
            switch register.kind {
            case .local:
                locals[slot] = newValue
            case .argument:
                arguments[slot] = newValue
            case .constant:
                constants[slot] = newValue
            case .this:
                fixed[0] = newValue
            case .callee:
                fixed[1] = newValue
            case .ignoredResult:
                fixed[2] = newValue
            case .unpooled:
                break
            }
        }
    }

    func isTemporary(_ register: RegisterID) -> Bool {
        self[register].isTemporary
    }

    // A local, the register a retain or release almost always names, is counted at the call site; any other kind
    // goes through the out-of-line copy, so a call site is one test of the kind, one bounds check and the count.
    @inline(always)
    mutating func retainUse(_ register: RegisterID) {
        guard register.kind == .local else {
            retainNonLocalUse(register)
            return
        }
        locals[Int(register.slot)].refCount += 1
    }

    @inline(always)
    mutating func releaseUse(_ register: RegisterID) {
        guard register.kind == .local else {
            releaseNonLocalUse(register)
            return
        }
        locals[Int(register.slot)].refCount -= 1
        assert(locals[Int(register.slot)].refCount >= 0)
    }

    @inline(never)
    private mutating func retainNonLocalUse(_ register: RegisterID) {
        withEntry(register) { $0.refCount += 1 }
    }

    @inline(never)
    private mutating func releaseNonLocalUse(_ register: RegisterID) {
        withEntry(register) { entry in
            entry.refCount -= 1
            assert(entry.refCount >= 0)
        }
    }

    func refCount(of register: RegisterID) -> Int32 {
        self[register].refCount
    }
}
