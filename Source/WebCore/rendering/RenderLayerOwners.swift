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

// RenderLayer as a uniquely owned type; RenderLayerOwners, the store that owns every renderer's layer; and
// RenderLayerLinks, the only writer of the layers' tree links, whose edits only RenderLayerTree.swift can call.
// RenderLayerModelObject's C++ (RenderLayerOwnership.cpp) holds the store and is the only code that can make it or reach
// it.

internal import WebCore_Private

/// The argument of RenderLayer's factory. Only this file can make one (its stored property is private to this file, so
/// an initializer elsewhere cannot initialize it), so only the store below can make a layer.
struct RenderLayerCreation {
    fileprivate let renderer: WebCore.RenderLayerModelObject

    fileprivate init(_ renderer: WebCore.RenderLayerModelObject) {
        self.renderer = renderer
    }
}

// WebCore.RenderLayerFactory names this file in SWIFT_PRIVATE_FILEID: only this file can make or claim a layer, or
// read or write its links and its owner state.
extension WebCore.RenderLayerFactory {
    fileprivate static func make(_ creation: RenderLayerCreation) -> WebCore.RenderLayer {
        create(creation.renderer)
    }

    fileprivate static func claimLayer(_ layer: WebCore.RenderLayer) -> Bool {
        claim(layer)
    }

    fileprivate static func layerDestructionCount() -> UInt64 {
        destructionCount()
    }

    // Called only by didAssignUniqueOwnerHandle, once per layer.
    fileprivate static func writeOwnerHandle(of layer: borrowing WebCore.RenderLayer, _ handle: UInt64) {
        setOwnerHandle(layer, handle)
    }

    // Called only by prepareForRelease, once per layer, after the layer is unlinked and before its release.
    fileprivate static func markDropping(_ layer: borrowing WebCore.RenderLayer) {
        setDropping(layer)
    }
}

extension WebCore.RenderLayer: UniquelyOwnable {
    typealias FactoryArgument = RenderLayerCreation
    typealias Identity = UInt64
    typealias OwnerAttachment = LayerWeakFields

    static func makeForUniqueOwner(
        _ creation: RenderLayerCreation,
        token: borrowing UniqueOwnerToken<WebCore.RenderLayer>
    ) -> WebCore.RenderLayer {
        WebCore.RenderLayerFactory.make(creation)
    }

    func claimUniqueOwner(token: borrowing UniqueOwnerToken<WebCore.RenderLayer>) -> Bool {
        WebCore.RenderLayerFactory.claimLayer(self)
    }

    static func destructionCountForUniqueOwner(token: borrowing UniqueOwnerToken<WebCore.RenderLayer>) -> UInt64 {
        WebCore.RenderLayerFactory.layerDestructionCount()
    }

    func didAssignUniqueOwnerHandle(_ bits: UInt64, token: borrowing UniqueOwnerToken<WebCore.RenderLayer>) {
        WebCore.RenderLayerFactory.writeOwnerHandle(of: self, bits)
    }

    func identityForUniqueOwner(token: borrowing UniqueOwnerToken<WebCore.RenderLayer>) -> UInt64 {
        ownerHandleValue
    }

    // While a layer is being released, a weak reference to it gives only its identity.
    static func dyingObjectForUniqueOwner(
        _ layer: UInt64,
        token: borrowing UniqueOwnerToken<WebCore.RenderLayer>
    ) -> WebCore.RenderLayer? {
        nil
    }

    // Every release of a layer's owner: unlinks the layer first when its render tree is being destroyed, traps if it is
    // still linked, and marks it dropping, so that no edit can link it again.
    static func prepareForRelease(
        _ layer: borrowing WebCore.RenderLayer,
        teardown: Bool,
        token: borrowing UniqueOwnerToken<WebCore.RenderLayer>
    ) {
        WebCore.RenderLayerFactory.unlinkForDrop(layer, teardown: teardown)
        WebCore.RenderLayerFactory.markDropping(layer)
    }

    static func isSameObject(_ a: WebCore.RenderLayer, _ b: WebCore.RenderLayer) -> Bool {
        assert(a.ownerHandleValue != 0 && b.ownerHandleValue != 0)
        return a.ownerHandleValue == b.ownerHandleValue
    }

    static func isSameIdentity(_ a: UInt64, _ b: UInt64) -> Bool {
        a == b
    }
}

/// Whether a and b are the same layer, or both nil.
func isSameRenderLayer(_ a: WebCore.RenderLayer?, _ b: WebCore.RenderLayer?) -> Bool {
    (a?.ownerHandleValue ?? 0) == (b?.ownerHandleValue ?? 0)
}

/// The weak references a layer keeps to other layers, made when the first is set and kept until the layer's release
/// ends.
final class LayerWeakFields {
    fileprivate var backingProvider = UniqueOwnerWeak<WebCore.RenderLayer>()
    fileprivate var backingProviderAtEndOfCompositingUpdate = UniqueOwnerWeak<WebCore.RenderLayer>()
    fileprivate var enclosingPagination = UniqueOwnerWeak<WebCore.RenderLayer>()

    fileprivate init() {}
}

/// The only writer of the layers' tree links: each edit writes the links RenderLayer::addChild and removeChild write.
///
/// The edits take a RenderLayerLinkEdit, which only RenderLayerTree.swift can make: its callers update what depends on
/// the links.
enum RenderLayerLinks {
    /// Links child as parent's last child, or before `before`, which must be one of parent's children. Traps unless all
    /// three are owned layers and child has no parent and no siblings. Inlined into its callers' edits, so that an edit
    /// is one frame.
    @inline(always)
    static func add(
        _ child: WebCore.RenderLayer,
        to parent: WebCore.RenderLayer,
        before: WebCore.RenderLayer?,
        _ edit: borrowing RenderLayerLinkEdit
    ) {
        WebCore.RenderLayerFactory.linkChild(child, to: parent, before: before)
    }

    /// Takes child out of parent's children. Child need not be one of them: one that is unlinked stays so, and one that is
    /// another layer's child also leaves that layer's first and last child. Traps unless both are owned layers.
    ///
    /// The paint-order lists hold weak pointers to layers, so the removal dirties the lists that may name child, as
    /// RenderLayer::removeChild does: after its siblings and its parent's first and last child no longer name it, and
    /// while its own links still lead to its stacking context. Nothing between these steps can free a layer or read a
    /// list. A child of another layer leaves that layer's lists too, so that no list names it once it is unlinked.
    @inline(always)
    static func remove(_ child: WebCore.RenderLayer, from parent: WebCore.RenderLayer, _ edit: borrowing RenderLayerLinkEdit) {
        let childHasOtherParent = WebCore.RenderLayerFactory.unlinkChildFromSiblings(child, from: parent)
        parent.dirtyPaintOrderListsOnChildChange(child)
        if childHasOtherParent {
            // Its own parent's normal-flow list may still name it, and nothing would dirty that list later.
            child.dirtyPaintOrderListsOfParent()
        }
        WebCore.RenderLayerFactory.clearLinks(ofUnlinkedChild: child)
    }
}

// The link edits, in RenderLayerFactory's extension so that they can read and write the links. A link names a live
// layer: a layer is linked only while its owner holds it, every edit keeps the links symmetric by its preconditions, and
// the drop unlinks a layer before it frees it.
extension WebCore.RenderLayerFactory {
    @inline(always)
    fileprivate static func linkChild(
        _ child: WebCore.RenderLayer,
        to parent: WebCore.RenderLayer,
        before: WebCore.RenderLayer?
    ) {
        precondition(
            child.isOwnedForSwift() && parent.isOwnedForSwift() && (before?.isOwnedForSwift() ?? true),
            "RenderLayerFactory: a layer that is not owned"
        )
        precondition(!isSameRenderLayer(child, parent), "RenderLayerFactory: a child of itself")
        precondition(
            child.parent() == nil && child.previousSibling() == nil && child.nextSibling() == nil,
            "RenderLayerFactory: the child is already linked"
        )
        precondition(
            before == nil || isSameRenderLayer(before?.parent(), parent),
            "RenderLayerFactory: the next sibling is not a child of the parent"
        )
        let previous = if let before { before.previousSibling() } else { parent.lastChild() }
        if let previous {
            setPreviousSibling(child, previous)
            setNextSibling(previous, child)
        } else {
            setFirstChild(parent, child)
        }
        if let before {
            setPreviousSibling(before, child)
            setNextSibling(child, before)
        } else {
            setLastChild(parent, child)
        }
        setParent(child, parent)
    }

    // The first part of RenderLayerLinks.remove: child's siblings and its parent's first and last child no longer name
    // it; its own links are left for clearLinks(ofUnlinkedChild:). Returns whether child's parent is a layer other than
    // `parent`.
    @inline(always)
    fileprivate static func unlinkChildFromSiblings(
        _ child: WebCore.RenderLayer,
        from parent: WebCore.RenderLayer
    ) -> Bool {
        precondition(
            child.isOwnedForSwift() && parent.isOwnedForSwift(),
            "RenderLayerFactory: a layer that is not owned"
        )
        let previous = child.previousSibling()
        let next = child.nextSibling()
        if let previous {
            setNextSibling(previous, next)
        }
        if let next {
            setPreviousSibling(next, previous)
        }
        leaveFirstAndLast(child, of: parent, previous, next)
        if let otherParent = child.parent(), !isSameRenderLayer(otherParent, parent) {
            leaveFirstAndLast(child, of: otherParent, previous, next)
            return true
        }
        return false
    }

    // The second part of RenderLayerLinks.remove.
    @inline(always)
    fileprivate static func clearLinks(ofUnlinkedChild child: WebCore.RenderLayer) {
        setPreviousSibling(child, nil)
        setNextSibling(child, nil)
        setParent(child, nil)
    }

    /// Unlinks a layer whose owner is dropping it.
    ///
    /// With teardown, takes it out of its parent's children or its siblings, and leaves its children without a parent,
    /// linked to each other; otherwise it must have no links. Traps unless its links are then all clear.
    fileprivate static func unlinkForDrop(_ layer: borrowing WebCore.RenderLayer, teardown: Bool) {
        if teardown {
            let parent = layer.parent()
            let previous = layer.previousSibling()
            let next = layer.nextSibling()
            if let previous {
                setNextSibling(previous, next)
            } else if let parent {
                setFirstChild(parent, next)
            }
            if let next {
                setPreviousSibling(next, previous)
            } else if let parent {
                setLastChild(parent, previous)
            }
            var child = layer.firstChild()
            while let current = child {
                setParent(current, nil)
                child = current.nextSibling()
            }
            setParent(layer, nil)
            setPreviousSibling(layer, nil)
            setNextSibling(layer, nil)
            setFirstChild(layer, nil)
            setLastChild(layer, nil)
        }
        precondition(
            layer.parent() == nil && layer.previousSibling() == nil
                && layer.nextSibling() == nil && layer.firstChild() == nil
                && layer.lastChild() == nil,
            "RenderLayerFactory: the layer is still linked"
        )
    }

    private static func leaveFirstAndLast(
        _ child: WebCore.RenderLayer,
        of parent: WebCore.RenderLayer,
        _ previous: WebCore.RenderLayer?,
        _ next: WebCore.RenderLayer?
    ) {
        if isSameRenderLayer(parent.firstChild(), child) {
            setFirstChild(parent, next)
        }
        if isSameRenderLayer(parent.lastChild(), child) {
            setLastChild(parent, previous)
        }
    }
}

@_expose(Cxx)
final class RenderLayerOwners {
    private let nodes = UniqueOwnerNodes<WebCore.RenderLayer>()

    @_expose(Cxx)
    init(_ key: WebCore.RenderLayerOwnersKey) {}

    /// Makes a layer for the renderer, owned by the store, and returns its owner handle.
    @_expose(Cxx)
    func make(_ renderer: WebCore.RenderLayerModelObject) -> UInt64 {
        nodes.make(RenderLayerCreation(renderer)).bits
    }

    /// Frees the layer that the handle's owner owns, unlinking it first when its render tree is being destroyed. Traps if
    /// the handle names no owner, or another layer's, if the layer is linked outside teardown, and if anything else still
    /// holds the layer after the release.
    @_expose(Cxx)
    func drop(_ owner: UInt64, _ expectedOwner: UInt64, _ renderTreeBeingDestroyed: Bool) {
        removeRenderLayerFilterState(for: owner)
        removeRenderLayerSVGState(for: owner)
        nodes.drop(UniqueOwnerKey(bits: owner, identity: expectedOwner), teardown: renderTreeBeingDestroyed)
    }

    /// One of the layer's weak references (LayerWeakField), read as its owner handle without retaining its target. The
    /// layer may be one whose drop is releasing it.
    @_expose(Cxx)
    func weakField(_ field: UInt8, _ owner: UInt64) -> UInt64 {
        let fields = nodes.attachment(UniqueOwnerKey(bits: owner, identity: owner))
        let weak: UniqueOwnerWeak<WebCore.RenderLayer>?
        // The values of WebCore::RenderLayer::LayerWeakField, pinned in RenderLayerOwnership.cpp.
        switch field {
        case 1:
            weak = fields?.backingProvider
        case 2:
            weak = fields?.backingProviderAtEndOfCompositingUpdate
        case 4:
            weak = fields?.enclosingPagination
        default:
            preconditionFailure("RenderLayerOwners: no such weak reference")
        }
        return weak?.identity ?? 0
    }

    /// Sets one of the layer's weak references to the target, which must be a layer the store holds, or to 0. The
    /// layer may be one whose drop is releasing it.
    @_expose(Cxx)
    func setWeakField(_ field: UInt8, _ owner: UInt64, _ targetOwner: UInt64) {
        let key = UniqueOwnerKey<WebCore.RenderLayer>(bits: owner, identity: owner)
        let fields: LayerWeakFields?
        let weak: UniqueOwnerWeak<WebCore.RenderLayer>
        if targetOwner == 0 {
            fields = nodes.attachment(key)
            weak = UniqueOwnerWeak()
        } else {
            weak = nodes.weak(UniqueOwnerKey(bits: targetOwner, identity: targetOwner))
            fields = nodes.attachment(key, making: LayerWeakFields.init)
        }
        // The values of WebCore::RenderLayer::LayerWeakField, pinned in RenderLayerOwnership.cpp.
        switch field {
        case 1:
            fields?.backingProvider = weak
        case 2:
            fields?.backingProviderAtEndOfCompositingUpdate = weak
        case 4:
            fields?.enclosingPagination = weak
        default:
            preconditionFailure("RenderLayerOwners: no such weak reference")
        }
    }
}

#if hasFeature(Embedded)
// The generated C++ header constructs a class by passing its metatype to the initializer, which in Embedded
// Swift has no metadata accessor to come from, so C++ calls this free function instead.
@_expose(Cxx)
func makeRenderLayerOwners(_ key: WebCore.RenderLayerOwnersKey) -> RenderLayerOwners {
    RenderLayerOwners(key)
}
#endif
