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
// THE POSSIBILITY OF SUCH DAMAGE.

// The platform safety layer (UNSAFETY.md, "P"): Swift reaches the Swift state a C++ class holds in an
// IPC::SwiftInlineState with no `unsafe` at the call. The only `unsafe` of the design is in this file.
// FIXME: (rdar://192229219) Once a C++ class Swift imports can hold a Swift object and Swift can read it back, the C++
// class holds its state as its Swift class, and `swiftState` becomes a plain property with none of the `unsafe` below.

import WebKit_Platform_IPC

/// A C++ class that holds its Swift state in an `IPC::SwiftInlineState` and declares
/// `SWIFT_INLINE_STATE_ACCESSOR(<its member>)`; its conformance names the Swift class its constructor sets.
protocol SwiftInlineStateHolder {
    associatedtype SwiftState: AnyObject, Sendable

    /// The slot's token: the object the holder's `SwiftInlineState` holds at +1, unretained, or null before it is set
    /// and once the holder's destructor has begun. Only a `SwiftInlineState` makes a token that is not null. Only this
    /// file calls it.
    @unsafe
    func swiftInlineStateObject() -> IPC.SwiftInlineStateObject
}

extension SwiftInlineStateHolder {
    /// The state, retained for as long as the caller keeps it: one retain and release per use.
    var swiftState: SwiftState {
        @inline(always)
        get {
            // Safety: the slot's +1 keeps the object alive while the holder is, and withExtendedLifetime(self)
            // keeps the holder alive across pointer extraction, type verification, and takeUnretainedValue().
            withExtendedLifetime(self) {
                unsafe checkedStateObject().takeUnretainedValue()
            }
        }
    }

    /// The one way to mint what Swift receives: the slot's object as an unretained SwiftState, once it is known to be
    /// set, not yet cleared by the slot's destructor, and exactly the class the conformance names.
    @unsafe
    @inline(always)
    private func checkedStateObject() -> Unmanaged<SwiftState> {
        guard let object = unsafe swiftInlineStateObject().pointer() else {
            fatalError("the Swift state is read before it is set or after its slot's destructor began")
        }
        // Safety: the object is a live Swift class instance for the check: SwiftInlineState::set accepts only an exposed
        // Swift class, the slot holds it at +1 until the destructor, and the caller's reference keeps the holder alive.
        let isSwiftState = unsafe Unmanaged<AnyObject>.fromOpaque(object)
            ._withUnsafeGuaranteedRef {
                ObjectIdentifier(type(of: $0)) == ObjectIdentifier(SwiftState.self)
            }
        guard isSwiftState else {
            fatalError("the Swift state is read as a class other than the one its holder set")
        }
        // Safety: the identity check above makes the object exactly a SwiftState.
        return unsafe Unmanaged<SwiftState>.fromOpaque(object)
    }
}
