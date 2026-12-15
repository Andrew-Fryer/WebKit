// Copyright (C) 2008-2023, 2026 Apple Inc. All rights reserved.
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

// MARK: Property access

extension BytecodeGenerator {
    // The innermost for-in context enumerating into `property`, if any.
    private func forInContextIndex(enumerating property: RegisterID) -> Int? {
        scratch.value.innermostForInContext(enumerating: property)
    }

    private mutating func assertNotIndex(_ property: JSC.Identifier, in context: inout GeneratorContext) {
        assert(Optional(fromCxx: context.parseIndex(property)) == nil, "Indexed properties should be handled with get_by_val.")
    }

    mutating func emitInByVal(_ dst: RegisterID, property: RegisterID, base: RegisterID, in context: inout GeneratorContext) -> RegisterID {
        if let index = forInContextIndex(enumerating: property) {
            let forIn = scratch.value.forInContextStack[index].enumeration
            OpEnumeratorInByVal.emit(
                into: &sink,
                context: &context,
                dst: dst.virtualRegister,
                base: base.virtualRegister,
                mode: forIn.mode.virtualRegister,
                propertyName: property.virtualRegister,
                index: forIn.propertyOffset.virtualRegister,
                enumerator: forIn.enumerator.virtualRegister,
                size: .wide32
            )
            scratch.value.forInContextStack[index].addInInst(UInt32(sink.lastInstruction.offset), propertyRegIndex: property.index)
            return dst
        }
        OpInByVal.emit(
            into: &sink,
            context: &context,
            dst: dst.virtualRegister,
            base: base.virtualRegister,
            property: property.virtualRegister
        )
        return dst
    }

    mutating func emitInById(
        _ dst: RegisterID,
        base: RegisterID,
        property: JSC.Identifier,
        in context: inout GeneratorContext
    ) -> RegisterID {
        let propertyIndex = addConstant(property, in: &context)
        OpInById.emit(into: &sink, context: &context, dst: dst.virtualRegister, base: base.virtualRegister, property: propertyIndex)
        return dst
    }

    mutating func emitGetLength(_ dst: RegisterID, base: RegisterID, in context: inout GeneratorContext) -> RegisterID {
        let killed = kill(dst, in: &context)
        let valueProfile = nextValueProfileIndex(in: &context)
        OpGetLength.emit(
            into: &sink,
            context: &context,
            dst: killed.virtualRegister,
            base: base.virtualRegister,
            valueProfile: valueProfile
        )
        return dst
    }

    mutating func emitGetById(
        _ dst: RegisterID,
        base: RegisterID,
        property: JSC.Identifier,
        in context: inout GeneratorContext
    ) -> RegisterID {
        assertNotIndex(property, in: &context)
        if key(of: property, in: &context) == key(.length, in: &context) {
            return emitGetLength(dst, base: base, in: &context)
        }
        let killed = kill(dst, in: &context)
        let propertyIndex = addConstant(property, in: &context)
        let valueProfile = nextValueProfileIndex(in: &context)
        OpGetById.emit(
            into: &sink,
            context: &context,
            dst: killed.virtualRegister,
            base: base.virtualRegister,
            property: propertyIndex,
            valueProfile: valueProfile
        )
        return dst
    }

    // The same, for one of the VM's names: its key is read from the context's table, so the name is neither copied out
    // nor kept alive again (C++ passes propertyNames()'s by reference). The constant and its index are the Identifier
    // overload's: keys compare by the string's address. None of these names is an index.
    mutating func emitGetById(
        _ dst: RegisterID,
        base: RegisterID,
        property: WellKnownKey,
        in context: inout GeneratorContext
    ) -> RegisterID {
        if property == .length {
            return emitGetLength(dst, base: base, in: &context)
        }
        let killed = kill(dst, in: &context)
        let propertyIndex = addConstant(key: key(property, in: &context), in: &context)
        let valueProfile = nextValueProfileIndex(in: &context)
        OpGetById.emit(
            into: &sink,
            context: &context,
            dst: killed.virtualRegister,
            base: base.virtualRegister,
            property: propertyIndex,
            valueProfile: valueProfile
        )
        return dst
    }

    mutating func emitGetById(
        _ dst: RegisterID,
        base: RegisterID,
        thisValue: RegisterID,
        property: JSC.Identifier,
        in context: inout GeneratorContext
    ) -> RegisterID {
        assertNotIndex(property, in: &context)
        let killed = kill(dst, in: &context)
        let propertyIndex = addConstant(property, in: &context)
        let valueProfile = nextValueProfileIndex(in: &context)
        OpGetByIdWithThis.emit(
            into: &sink,
            context: &context,
            dst: killed.virtualRegister,
            base: base.virtualRegister,
            thisValue: thisValue.virtualRegister,
            property: propertyIndex,
            valueProfile: valueProfile
        )
        return dst
    }

    mutating func emitDirectGetById(
        _ dst: RegisterID,
        base: RegisterID,
        property: JSC.Identifier,
        in context: inout GeneratorContext
    ) -> RegisterID {
        assertNotIndex(property, in: &context)
        let killed = kill(dst, in: &context)
        let propertyIndex = addConstant(property, in: &context)
        let valueProfile = nextValueProfileIndex(in: &context)
        OpGetByIdDirect.emit(
            into: &sink,
            context: &context,
            dst: killed.virtualRegister,
            base: base.virtualRegister,
            property: propertyIndex,
            valueProfile: valueProfile
        )
        return dst
    }

    @discardableResult
    mutating func emitPutById(
        _ base: RegisterID,
        property: JSC.Identifier,
        value: RegisterID,
        in context: inout GeneratorContext
    ) -> RegisterID {
        assertNotIndex(property, in: &context)
        let propertyIndex = addConstant(property, in: &context)
        scratch.value.staticPropertyAnalyzer.putById(base, propertyIndex: propertyIndex)
        // is not direct
        OpPutById.emit(
            into: &sink,
            context: &context,
            base: base.virtualRegister,
            property: propertyIndex,
            value: value.virtualRegister,
            flags: JSC.PutByIdFlags.create(ecmaMode)
        )
        return value
    }

    @discardableResult
    mutating func emitPutById(
        _ base: RegisterID,
        thisValue: RegisterID,
        property: JSC.Identifier,
        value: RegisterID,
        in context: inout GeneratorContext
    ) -> RegisterID {
        assertNotIndex(property, in: &context)
        let propertyIndex = addConstant(property, in: &context)
        OpPutByIdWithThis.emit(
            into: &sink,
            context: &context,
            base: base.virtualRegister,
            thisValue: thisValue.virtualRegister,
            property: propertyIndex,
            value: value.virtualRegister,
            ecmaMode: ecmaMode
        )
        return value
    }

    @discardableResult
    mutating func emitDirectPutById(
        _ base: RegisterID,
        property: JSC.Identifier,
        value: RegisterID,
        in context: inout GeneratorContext
    ) -> RegisterID {
        assertNotIndex(property, in: &context)
        let propertyIndex = addConstant(property, in: &context)
        scratch.value.staticPropertyAnalyzer.putById(base, propertyIndex: propertyIndex)
        OpPutById.emit(
            into: &sink,
            context: &context,
            base: base.virtualRegister,
            property: propertyIndex,
            value: value.virtualRegister,
            flags: JSC.PutByIdFlags.createDirect(ecmaMode)
        )
        return value
    }

    mutating func emitPutGetterById(
        _ base: RegisterID,
        property: JSC.Identifier,
        propertyDescriptorOptions: UInt32,
        getter: RegisterID,
        in context: inout GeneratorContext
    ) {
        let propertyIndex = addConstant(property, in: &context)
        scratch.value.staticPropertyAnalyzer.putById(base, propertyIndex: propertyIndex)
        OpPutGetterById.emit(
            into: &sink,
            context: &context,
            base: base.virtualRegister,
            property: propertyIndex,
            attributes: propertyDescriptorOptions,
            accessor: getter.virtualRegister
        )
    }

    mutating func emitPutSetterById(
        _ base: RegisterID,
        property: JSC.Identifier,
        propertyDescriptorOptions: UInt32,
        setter: RegisterID,
        in context: inout GeneratorContext
    ) {
        let propertyIndex = addConstant(property, in: &context)
        scratch.value.staticPropertyAnalyzer.putById(base, propertyIndex: propertyIndex)
        OpPutSetterById.emit(
            into: &sink,
            context: &context,
            base: base.virtualRegister,
            property: propertyIndex,
            attributes: propertyDescriptorOptions,
            accessor: setter.virtualRegister
        )
    }

    mutating func emitPutGetterSetter(
        _ base: RegisterID,
        property: JSC.Identifier,
        attributes: UInt32,
        getter: RegisterID,
        setter: RegisterID,
        in context: inout GeneratorContext
    ) {
        let propertyIndex = addConstant(property, in: &context)
        scratch.value.staticPropertyAnalyzer.putById(base, propertyIndex: propertyIndex)
        OpPutGetterSetterById.emit(
            into: &sink,
            context: &context,
            base: base.virtualRegister,
            property: propertyIndex,
            attributes: attributes,
            getter: getter.virtualRegister,
            setter: setter.virtualRegister
        )
    }

    mutating func emitPutGetterByVal(
        _ base: RegisterID,
        property: RegisterID,
        propertyDescriptorOptions: UInt32,
        getter: RegisterID,
        in context: inout GeneratorContext
    ) {
        OpPutGetterByVal.emit(
            into: &sink,
            context: &context,
            base: base.virtualRegister,
            property: property.virtualRegister,
            attributes: propertyDescriptorOptions,
            accessor: getter.virtualRegister
        )
    }

    mutating func emitPutSetterByVal(
        _ base: RegisterID,
        property: RegisterID,
        propertyDescriptorOptions: UInt32,
        setter: RegisterID,
        in context: inout GeneratorContext
    ) {
        OpPutSetterByVal.emit(
            into: &sink,
            context: &context,
            base: base.virtualRegister,
            property: property.virtualRegister,
            attributes: propertyDescriptorOptions,
            accessor: setter.virtualRegister
        )
    }

    mutating func emitDeleteById(
        _ dst: RegisterID,
        base: RegisterID,
        property: JSC.Identifier,
        in context: inout GeneratorContext
    ) -> RegisterID {
        let propertyIndex = addConstant(property, in: &context)
        OpDelById.emit(
            into: &sink,
            context: &context,
            dst: dst.virtualRegister,
            base: base.virtualRegister,
            property: propertyIndex,
            ecmaMode: ecmaMode
        )
        return dst
    }

    mutating func emitGetByVal(_ dst: RegisterID, base: RegisterID, property: RegisterID, in context: inout GeneratorContext) -> RegisterID
    {
        if let index = forInContextIndex(enumerating: property) {
            let forIn = scratch.value.forInContextStack[index].enumeration
            let killed = kill(dst, in: &context)
            let valueProfile = nextValueProfileIndex(in: &context)
            // FIXME: We should have a better bytecode rewriter that can resize chunks.
            OpEnumeratorGetByVal.emit(
                into: &sink,
                context: &context,
                dst: killed.virtualRegister,
                base: base.virtualRegister,
                mode: forIn.mode.virtualRegister,
                propertyName: property.virtualRegister,
                index: forIn.propertyOffset.virtualRegister,
                enumerator: forIn.enumerator.virtualRegister,
                valueProfile: valueProfile,
                size: .wide32
            )
            scratch.value.forInContextStack[index].addGetInst(UInt32(sink.lastInstruction.offset), propertyRegIndex: property.index)
            return dst
        }
        let killed = kill(dst, in: &context)
        let valueProfile = nextValueProfileIndex(in: &context)
        OpGetByVal.emit(
            into: &sink,
            context: &context,
            dst: killed.virtualRegister,
            base: base.virtualRegister,
            property: property.virtualRegister,
            valueProfile: valueProfile
        )
        return dst
    }

    mutating func emitGetByVal(
        _ dst: RegisterID,
        base: RegisterID,
        thisValue: RegisterID,
        property: RegisterID,
        in context: inout GeneratorContext
    ) -> RegisterID {
        let killed = kill(dst, in: &context)
        let valueProfile = nextValueProfileIndex(in: &context)
        OpGetByValWithThis.emit(
            into: &sink,
            context: &context,
            dst: killed.virtualRegister,
            base: base.virtualRegister,
            thisValue: thisValue.virtualRegister,
            property: property.virtualRegister,
            valueProfile: valueProfile
        )
        return dst
    }

    mutating func emitGetPrototypeOf(_ dst: RegisterID, value: RegisterID, in context: inout GeneratorContext) -> RegisterID {
        let valueProfile = nextValueProfileIndex(in: &context)
        OpGetPrototypeOf.emit(
            into: &sink,
            context: &context,
            dst: dst.virtualRegister,
            value: value.virtualRegister,
            valueProfile: valueProfile
        )
        return dst
    }

    @discardableResult
    mutating func emitPutByVal(
        _ base: RegisterID,
        property: RegisterID,
        value: RegisterID,
        in context: inout GeneratorContext
    ) -> RegisterID {
        if let index = forInContextIndex(enumerating: property) {
            return emitEnumeratorPutByVal(index, base: base, property: property, value: value, in: &context)
        }
        OpPutByVal.emit(
            into: &sink,
            context: &context,
            base: base.virtualRegister,
            property: property.virtualRegister,
            value: value.virtualRegister,
            ecmaMode: ecmaMode
        )
        return value
    }

    @discardableResult
    mutating func emitPutByVal(
        _ base: RegisterID,
        thisValue: RegisterID,
        property: RegisterID,
        value: RegisterID,
        in context: inout GeneratorContext
    ) -> RegisterID {
        emitPutByValWithECMAMode(base, thisValue: thisValue, property: property, value: value, ecmaMode, in: &context)
    }

    @discardableResult
    mutating func emitPutByValWithECMAMode(
        _ base: RegisterID,
        thisValue: RegisterID,
        property: RegisterID,
        value: RegisterID,
        _ ecmaMode: JSC.ECMAMode,
        in context: inout GeneratorContext
    ) -> RegisterID {
        OpPutByValWithThis.emit(
            into: &sink,
            context: &context,
            base: base.virtualRegister,
            thisValue: thisValue.virtualRegister,
            property: property.virtualRegister,
            value: value.virtualRegister,
            ecmaMode: ecmaMode
        )
        return value
    }

    // `forInContext` is the context's index in scratch.forInContextStack.
    @discardableResult
    mutating func emitEnumeratorPutByVal(
        _ forInContext: Int,
        base: RegisterID,
        property: RegisterID,
        value: RegisterID,
        in context: inout GeneratorContext
    ) -> RegisterID {
        let forIn = scratch.value.forInContextStack[forInContext].enumeration
        // FIXME: We should have a better bytecode rewriter that can resize chunks.
        OpEnumeratorPutByVal.emit(
            into: &sink,
            context: &context,
            base: base.virtualRegister,
            mode: forIn.mode.virtualRegister,
            propertyName: property.virtualRegister,
            index: forIn.propertyOffset.virtualRegister,
            enumerator: forIn.enumerator.virtualRegister,
            value: value.virtualRegister,
            ecmaMode: ecmaMode,
            size: .wide32
        )
        scratch.value.forInContextStack[forInContext].addPutInst(UInt32(sink.lastInstruction.offset), propertyRegIndex: property.index)
        return value
    }

    @discardableResult
    mutating func emitDirectPutByVal(
        _ base: RegisterID,
        property: RegisterID,
        value: RegisterID,
        in context: inout GeneratorContext
    ) -> RegisterID {
        OpPutByValDirect.emit(
            into: &sink,
            context: &context,
            base: base.virtualRegister,
            property: property.virtualRegister,
            value: value.virtualRegister,
            ecmaMode: ecmaMode
        )
        return value
    }

    mutating func emitDeleteByVal(
        _ dst: RegisterID,
        base: RegisterID,
        property: RegisterID,
        in context: inout GeneratorContext
    ) -> RegisterID {
        OpDelByVal.emit(
            into: &sink,
            context: &context,
            dst: dst.virtualRegister,
            base: base.virtualRegister,
            property: property.virtualRegister,
            ecmaMode: ecmaMode
        )
        return dst
    }

    mutating func emitGetInternalField(_ dst: RegisterID, base: RegisterID, index: UInt32, in context: inout GeneratorContext) -> RegisterID
    {
        let valueProfile = nextValueProfileIndex(in: &context)
        OpGetInternalField.emit(
            into: &sink,
            context: &context,
            dst: dst.virtualRegister,
            base: base.virtualRegister,
            index: index,
            valueProfile: valueProfile
        )
        return dst
    }

    @discardableResult
    mutating func emitPutInternalField(
        _ base: RegisterID,
        index: UInt32,
        value: RegisterID,
        in context: inout GeneratorContext
    ) -> RegisterID {
        OpPutInternalField.emit(into: &sink, context: &context, base: base.virtualRegister, index: index, value: value.virtualRegister)
        return value
    }

    @discardableResult
    mutating func emitDefinePrivateField(
        _ base: RegisterID,
        property: RegisterID,
        value: RegisterID,
        in context: inout GeneratorContext
    ) -> RegisterID {
        OpPutPrivateName.emit(
            into: &sink,
            context: &context,
            base: base.virtualRegister,
            property: property.virtualRegister,
            value: value.virtualRegister,
            putKind: JSC.PrivateFieldPutKind.define()
        )
        return value
    }

    @discardableResult
    mutating func emitPrivateFieldPut(
        _ base: RegisterID,
        property: RegisterID,
        value: RegisterID,
        in context: inout GeneratorContext
    ) -> RegisterID {
        OpPutPrivateName.emit(
            into: &sink,
            context: &context,
            base: base.virtualRegister,
            property: property.virtualRegister,
            value: value.virtualRegister,
            putKind: JSC.PrivateFieldPutKind.set()
        )
        return value
    }

    mutating func emitGetPrivateName(
        _ dst: RegisterID,
        base: RegisterID,
        property: RegisterID,
        in context: inout GeneratorContext
    ) -> RegisterID {
        let valueProfile = nextValueProfileIndex(in: &context)
        OpGetPrivateName.emit(
            into: &sink,
            context: &context,
            dst: dst.virtualRegister,
            base: base.virtualRegister,
            property: property.virtualRegister,
            valueProfile: valueProfile
        )
        return dst
    }

    mutating func emitHasPrivateName(
        _ dst: RegisterID,
        base: RegisterID,
        property: RegisterID,
        in context: inout GeneratorContext
    ) -> RegisterID {
        OpHasPrivateName.emit(
            into: &sink,
            context: &context,
            dst: dst.virtualRegister,
            base: base.virtualRegister,
            property: property.virtualRegister
        )
        return dst
    }

    mutating func emitHasStructureWithFlags(
        _ dst: RegisterID,
        _ src: RegisterID,
        flags: UInt32,
        in context: inout GeneratorContext
    ) -> RegisterID {
        OpHasStructureWithFlags.emit(into: &sink, context: &context, dst: dst.virtualRegister, operand: src.virtualRegister, flags: flags)
        return dst
    }
}
