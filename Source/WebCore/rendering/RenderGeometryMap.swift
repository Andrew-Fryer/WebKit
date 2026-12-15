// Copyright (C) 2012, 2026 Apple Inc. All rights reserved.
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

internal import WebCore_Private

// Can be used while walking the Renderer tree to cache data about offsets and transforms.
struct RenderGeometryMapStorage {
    // Stores data about how to map from one renderer to its container (24 bytes; transforms live out-of-line).
    struct Step {
        var renderer: WebCore.RenderObject?
        var offset: WebCore.LayoutSize
        // Index into `transforms`, or -1 when there is no transform.
        var transformIndex: Int32
        var accumulatingTransform: Bool
        // Mapping depends on the input point, e.g. because of CSS columns.
        var isNonUniform: Bool
        var isFixedPosition: Bool
        var hasTransform: Bool
    }

    private var insertionPosition: Int?
    private var nonUniformStepsCount: Int = 0
    private var transformedStepsCount: Int = 0
    private var fixedStepsCount: Int = 0
    private var mapping: [Step] = []
    private var transforms: [WebCore.TransformationMatrix] = []
    private var freeTransformIndices: [Int32] = []
    private var accumulatedOffset = WebCore.LayoutSize()
    var mapCoordinatesFlagsRaw: UInt8

    init(flags: UInt8 = WebCore.MapCoordinatesMode.UseTransforms.rawValue) {
        self.mapCoordinatesFlagsRaw = flags
        self.mapping.reserveCapacity(32)
    }

    fileprivate init(empty: ()) {
        self.mapCoordinatesFlagsRaw = 0
    }

    private var hasNonUniformStep: Bool { nonUniformStepsCount != 0 }
    private var hasTransformStep: Bool { transformedStepsCount != 0 }
    private var hasFixedPositionStep: Bool { fixedStepsCount != 0 }

    func isEmpty() -> Bool {
        mapping.isEmpty
    }

    fileprivate var currentMappingCount: Int {
        mapping.count
    }

    func firstRendererIsRenderView() -> Bool {
        mapping.first?.renderer?.isRenderView() ?? false
    }

    mutating func beginInsertion() -> Int? {
        let previous = insertionPosition
        insertionPosition = mapping.count
        return previous
    }

    mutating func endInsertion(_ previous: Int?) {
        insertionPosition = previous
    }

    mutating func beginFlags(_ respectTransforms: Bool) -> UInt8 {
        let previous = mapCoordinatesFlagsRaw
        if !respectTransforms {
            mapCoordinatesFlagsRaw &= ~WebCore.MapCoordinatesMode.UseTransforms.rawValue
        }
        return previous
    }

    mutating func endFlags(_ previous: UInt8) {
        mapCoordinatesFlagsRaw = previous
    }

    private mutating func appendTransform(_ transform: WebCore.TransformationMatrix) -> Int32 {
        if let freeIndex = freeTransformIndices.popLast() {
            transforms[Int(freeIndex)] = transform
            return freeIndex
        }
        let index = Int32(transforms.count)
        transforms.append(transform)
        return index
    }

    func absoluteRect(_ rect: WebCore.FloatRect) -> WebCore.FloatRect {
        mapToContainer(rect, nil).boundingBox()
    }

    private func mapToContainer(_ transformState: WebCore.TransformStateView, _ container: WebCore.RenderLayerModelObject?) {
        // If the mapping includes something like columns, we have to go via renderers.
        if hasNonUniformStep {
            if let lastRenderer = mapping.last?.renderer {
                let flags = mapCoordinatesFlagsRaw | WebCore.MapCoordinatesMode.ApplyContainerFlip.rawValue
                WebCore.RenderGeometryMapBridge.mapLocalToContainer(lastRenderer, container, transformState, flags)
            }
            return
        }

        var inFixed = false
        var foundContainer = container == nil || (!mapping.isEmpty && WebCore.RenderObject.isSameRenderer(mapping[0].renderer, container))

        var i = mapping.count
        while i > 0 {
            i -= 1

            // If container is the RenderView (step 0) we want to apply its scroll offset.
            if i > 0 && WebCore.RenderObject.isSameRenderer(mapping[i].renderer, container) {
                foundContainer = true
                break
            }

            let stepHasTransform = mapping[i].hasTransform
            let stepIsFixedPosition = mapping[i].isFixedPosition
            let stepTransformIndex = mapping[i].transformIndex

            // If this box has a transform, it acts as a fixed position container
            // for fixed descendants, which prevents the propagation of 'fixed'
            // unless the layer itself is also fixed position.
            if i > 0 && stepHasTransform && !stepIsFixedPosition {
                inFixed = false
            } else if stepIsFixedPosition {
                inFixed = true
            }

            if i == 0 {
                // The root gets special treatment for fixed position
                if inFixed {
                    let offset = mapping[i].offset
                    transformState.move(offset.width(), offset.height(), WebCore.TransformState.FlattenTransform)
                }

                // A null container indicates mapping through the RenderView, so including its transform (the page scale).
                if container == nil && stepTransformIndex >= 0 {
                    transformState.applyTransform(transforms[Int(stepTransformIndex)], WebCore.TransformState.FlattenTransform)
                }
            } else {
                let accumulate: WebCore.TransformState.TransformAccumulation =
                    mapping[i].accumulatingTransform
                    ? WebCore.TransformState.AccumulateTransform
                    : WebCore.TransformState.FlattenTransform
                if stepTransformIndex >= 0 {
                    transformState.applyTransform(transforms[Int(stepTransformIndex)], accumulate)
                } else {
                    let offset = mapping[i].offset
                    transformState.move(offset.width(), offset.height(), accumulate)
                }
            }
        }

        assert(foundContainer)
    }

    func mapToContainer(_ point: WebCore.FloatPoint, _ container: WebCore.RenderLayerModelObject?) -> WebCore.FloatPoint {
        if !hasFixedPositionStep && !hasTransformStep && !hasNonUniformStep
            && (container == nil || (!mapping.isEmpty && WebCore.RenderObject.isSameRenderer(mapping[0].renderer, container)))
        {
            var result = point
            result.move(WebCore.FloatSize(accumulatedOffset.width().toFloat(), accumulatedOffset.height().toFloat()))
            return result
        }

        var transformState = WebCore.TransformState(WebCore.TransformState.ApplyTransformDirection, point)
        let view = WebCore.TransformStateView(&transformState)
        mapToContainer(view, container)
        return view.mappedPoint()
    }

    func mapToContainer(_ rect: WebCore.FloatRect, _ container: WebCore.RenderLayerModelObject?) -> WebCore.FloatQuad {
        if !hasFixedPositionStep && !hasTransformStep && !hasNonUniformStep
            && (container == nil || (!mapping.isEmpty && WebCore.RenderObject.isSameRenderer(mapping[0].renderer, container)))
        {
            var result = WebCore.FloatQuad(rect)
            result.move(WebCore.FloatSize(accumulatedOffset.width().toFloat(), accumulatedOffset.height().toFloat()))
            return result
        }

        var transformState = WebCore.TransformState(WebCore.TransformState.ApplyTransformDirection, rect.center(), WebCore.FloatQuad(rect))
        let view = WebCore.TransformStateView(&transformState)
        mapToContainer(view, container)
        return view.mappedQuad()
    }

    @inline(never)
    private mutating func insertStepSlow(_ step: Step, at index: Int) {
        mapping.insert(step, at: index)
    }

    mutating func push(
        _ renderer: WebCore.RenderObject?,
        _ offsetFromContainer: WebCore.LayoutSize,
        accumulatingTransform: Bool = false,
        isNonUniform: Bool = false,
        isFixedPosition: Bool = false,
        hasTransform: Bool = false,
        appendToEnd: Bool = false
    ) {
        guard let insertIndex = insertionPosition else {
            preconditionFailure("RenderGeometryMap: push called without active insertion position")
        }

        let step = Step(
            renderer: renderer,
            offset: offsetFromContainer,
            transformIndex: -1,
            accumulatingTransform: accumulatingTransform,
            isNonUniform: isNonUniform,
            isFixedPosition: isFixedPosition,
            hasTransform: hasTransform
        )
        if appendToEnd || insertIndex == mapping.count {
            mapping.append(step)
        } else {
            insertStepSlow(step, at: insertIndex)
        }
        stepInserted(
            isRenderView: renderer?.isRenderView() ?? false,
            offset: offsetFromContainer,
            isNonUniform: isNonUniform,
            hasStepTransform: false,
            isFixedPosition: isFixedPosition
        )
    }

    mutating func push(
        _ renderer: WebCore.RenderObject?,
        _ transform: WebCore.TransformationMatrix,
        accumulatingTransform: Bool = false,
        isNonUniform: Bool = false,
        isFixedPosition: Bool = false,
        hasTransform: Bool = false,
        appendToEnd: Bool = false
    ) {
        guard let insertIndex = insertionPosition else {
            preconditionFailure("RenderGeometryMap: push called without active insertion position")
        }

        let stepOffset: WebCore.LayoutSize
        let stepTransformIndex: Int32
        if !transform.isIntegerTranslation() {
            stepOffset = WebCore.LayoutSize()
            stepTransformIndex = appendTransform(transform)
        } else {
            stepOffset = WebCore.LayoutSize(WebCore.LayoutUnit(transform.e()), WebCore.LayoutUnit(transform.f()))
            stepTransformIndex = -1
        }

        let step = Step(
            renderer: renderer,
            offset: stepOffset,
            transformIndex: stepTransformIndex,
            accumulatingTransform: accumulatingTransform,
            isNonUniform: isNonUniform,
            isFixedPosition: isFixedPosition,
            hasTransform: hasTransform
        )
        if appendToEnd || insertIndex == mapping.count {
            mapping.append(step)
        } else {
            insertStepSlow(step, at: insertIndex)
        }
        stepInserted(
            isRenderView: renderer?.isRenderView() ?? false,
            offset: stepOffset,
            isNonUniform: isNonUniform,
            hasStepTransform: stepTransformIndex >= 0,
            isFixedPosition: isFixedPosition
        )
    }

    mutating func pushView(
        _ view: WebCore.RenderObject?,
        _ scrollOffset: WebCore.LayoutSize,
        _ transform: WebCore.TransformationMatrix? = nil,
        appendToEnd: Bool = false
    ) {
        guard let insertIndex = insertionPosition else {
            preconditionFailure("RenderGeometryMap: pushView called without active insertion position")
        }
        // The view should always be the first step.
        assert(insertIndex == 0)

        let stepTransformIndex: Int32 =
            if let transform {
                appendTransform(transform)
            } else {
                -1
            }

        let step = Step(
            renderer: view,
            offset: scrollOffset,
            transformIndex: stepTransformIndex,
            accumulatingTransform: false,
            isNonUniform: false,
            isFixedPosition: false,
            hasTransform: stepTransformIndex >= 0
        )
        if appendToEnd || insertIndex == mapping.count {
            mapping.append(step)
        } else {
            insertStepSlow(step, at: insertIndex)
        }
        stepInserted(
            isRenderView: view?.isRenderView() ?? false,
            offset: scrollOffset,
            isNonUniform: false,
            hasStepTransform: stepTransformIndex >= 0,
            isFixedPosition: false
        )
    }

    mutating func pushRenderFragmentedFlow(_ fragmentedFlow: WebCore.RenderObject?) {
        let step = Step(
            renderer: fragmentedFlow,
            offset: WebCore.LayoutSize(),
            transformIndex: -1,
            accumulatingTransform: false,
            isNonUniform: false,
            isFixedPosition: false,
            hasTransform: false
        )
        mapping.append(step)
        stepInserted(
            isRenderView: fragmentedFlow?.isRenderView() ?? false,
            offset: WebCore.LayoutSize(),
            isNonUniform: false,
            hasStepTransform: false,
            isFixedPosition: false
        )
    }

    @MainActor
    mutating func pushMappingsToAncestor(
        _ layerArg: WebCore.RenderLayer,
        _ ancestorLayer: WebCore.RenderLayer?,
        _ respectTransforms: Bool = true
    ) {
        guard let ancestorLayer else {
            assert(isEmpty())
            pushMappingsToAncestorElementSwift(layerArg.renderer().view(), nil)

            let previousInsertionPosition = beginInsertion()
            defer { endInsertion(previousInsertionPosition) }

            var layer = layerArg
            while let parent = layer.parent() {
                pushMappingsToAncestor(layer, parent, respectTransforms)
                layer = parent
            }
            assert(firstRendererIsRenderView())
            return
        }

        let previousFlags = beginFlags(respectTransforms)
        defer { endFlags(previousFlags) }

        let renderer = layerArg.renderer()

        // We have to visit all the renderers to detect flipped blocks. This might defeat the gains
        // from mapping via layers.
        if canMapBetweenRenderersViaLayers(renderer, ancestorLayer.renderer()) {
            let layerOffset = layerArg.offsetFromAncestor(ancestorLayer, WebCore.RenderLayer.DontAdjustForColumns)

            // The RenderView must be pushed first.
            if isEmpty() {
                assert(ancestorLayer.renderer().isRenderView())
                pushMappingsToAncestorElementSwift(ancestorLayer.renderer(), nil)
            }

            let previousInsertionPosition = beginInsertion()
            defer { endInsertion(previousInsertionPosition) }
            push(
                renderer,
                layerOffset,
                accumulatingTransform: true,
                isNonUniform: false,
                isFixedPosition: false,
                hasTransform: false
            )
            return
        }

        let ancestorRenderer = ancestorLayer.renderer()
        pushMappingsToAncestorElementSwift(renderer, ancestorRenderer)
    }

    private mutating func pushBoxModelOntoGeometryMap(
        _ current: WebCore.RenderElement,
        _ repaintContainer: borrowing WebCore.RenderLayerModelObject?,
        _ container: WebCore.RenderElement,
        _ containerSkipped: Bool,
        appendToEnd: Bool
    ) {
        let isFixedPos = current.isFixedPositioned()
        var adjustmentForSkippedAncestor = WebCore.LayoutSize()
        if containerSkipped, let rc = copy repaintContainer {
            let delta = rc.offsetFromAncestorContainerSwift(container)
            adjustmentForSkippedAncestor = WebCore.LayoutSize(
                WebCore.LayoutUnit() - delta.width(),
                WebCore.LayoutUnit() - delta.height()
            )
        }

        let offsetDependsOnPoint =
            (container.isRenderBox() && container.writingMode().isBlockFlipped())
            || container.isRenderFragmentedFlow()
        var containerOffset = current.offsetFromContainerSwift(container, WebCore.LayoutPoint())

        let preserve3D = current.participatesInPreserve3DSwift()
        let useTransforms = (mapCoordinatesFlagsRaw & WebCore.MapCoordinatesMode.UseTransforms.rawValue) != 0
        if useTransforms && current.shouldUseTransformFromContainerSwift(container) {
            var transform = WebCore.TransformationMatrix()
            current.computeTransformFromContainerSwift(containerOffset, into: &transform)
            if !adjustmentForSkippedAncestor.isZero() {
                transform.translateRightBy(
                    adjustmentForSkippedAncestor.width().toDouble(),
                    adjustmentForSkippedAncestor.height().toDouble()
                )
            }
            push(
                current,
                transform,
                accumulatingTransform: preserve3D,
                isNonUniform: offsetDependsOnPoint,
                isFixedPosition: isFixedPos,
                hasTransform: current.isTransformed(),
                appendToEnd: appendToEnd
            )
        } else {
            containerOffset = containerOffset + adjustmentForSkippedAncestor
            push(
                current,
                containerOffset,
                accumulatingTransform: preserve3D,
                isNonUniform: offsetDependsOnPoint,
                isFixedPosition: isFixedPos,
                hasTransform: current.isTransformed(),
                appendToEnd: appendToEnd
            )
        }
    }

    fileprivate mutating func pushNonSVGMappingToContainer(
        _ current: WebCore.RenderElement,
        _ ancestorRenderer: borrowing WebCore.RenderLayerModelObject?,
        appendToEnd: Bool
    ) -> WebCore.RenderElement? {
        if current.isRenderView(), let renderView = current.asRenderView() {
            assert(ancestorRenderer == nil || WebCore.isSameLayerModelContainer(ancestorRenderer, current))
            let scrollPosition = renderView.frameView().scrollPositionRespectingCustomFixedPosition()
            let scrollOffset = WebCore.toLayoutSize(scrollPosition)
            if ancestorRenderer == nil && current.shouldUseTransformFromContainerSwift(nil) {
                pushView(current, scrollOffset, renderView.transformFromContainerForViewSwift(), appendToEnd: appendToEnd)
            } else {
                pushView(current, scrollOffset, nil, appendToEnd: appendToEnd)
            }
            return nil
        }

        if current.isRenderBoxModelObject() {
            assert(!WebCore.isSameLayerModelContainer(ancestorRenderer, current))
            var ancestorSkipped = false
            guard let container = current.containerSwift(ancestorRenderer, &ancestorSkipped) else {
                return nil
            }
            pushBoxModelOntoGeometryMap(current, ancestorRenderer, container, ancestorSkipped, appendToEnd: appendToEnd)
            return ancestorSkipped ? (copy ancestorRenderer) : container
        }

        assert(!WebCore.isSameLayerModelContainer(ancestorRenderer, current))
        guard let container = (current as WebCore.RenderObject).parent() else {
            return nil
        }
        var offset = WebCore.LayoutSize()
        if container.isRenderBox(), let box = container.asRenderBox() {
            let scrollPos = box.scrollPositionSwift()
            offset = WebCore.LayoutSize(
                WebCore.LayoutUnit(-scrollPos.x()),
                WebCore.LayoutUnit(-scrollPos.y())
            )
        }
        push(current, offset, accumulatingTransform: false, appendToEnd: appendToEnd)
        return container
    }

    fileprivate mutating func reverseAppendedSteps(from startIndex: Int) {
        if mapping.count - startIndex > 1 {
            mapping[startIndex...].reverse()
        }
    }

    @MainActor
    mutating func pushMappingsToAncestorElementSwift(
        _ rendererArg: WebCore.RenderElement?,
        _ ancestorRenderer: WebCore.RenderLayerModelObject?
    ) {
        let startIndex = mapping.count
        let previousInsertionPosition = beginInsertion()
        defer { endInsertion(previousInsertionPosition) }

        var appendingForReverse = true
        var renderer = rendererArg
        while let current = renderer {
            if current.isSVGRenderer() || current.isRenderFragmentedFlow() {
                if appendingForReverse {
                    reverseAppendedSteps(from: startIndex)
                    appendingForReverse = false
                }
                renderer = pushSingleMappingViaBridge(current, ancestorRenderer)
            } else {
                renderer = pushNonSVGMappingToContainer(current, ancestorRenderer, appendToEnd: appendingForReverse)
            }
            if renderer == nil || WebCore.RenderObject.isSameRenderer(renderer, ancestorRenderer) {
                break
            }
        }

        if appendingForReverse {
            reverseAppendedSteps(from: startIndex)
        }

        assert(isEmpty() || firstRendererIsRenderView())
    }

    @inline(never)
    @MainActor
    private mutating func pushSingleMappingViaBridge(
        _ current: WebCore.RenderElement,
        _ ancestorRenderer: WebCore.RenderLayerModelObject?
    ) -> WebCore.RenderElement? {
        var nextRenderer: WebCore.RenderElement?
        RenderGeometryMapRegistry.shared.withBorrowedStorage(&self) { handle in
            nextRenderer = WebCore.RenderGeometryMapBridge.pushMappingToContainer(handle, current, ancestorRenderer)
        }
        return nextRenderer
    }

    mutating func popMappingsToAncestor(_ ancestorRenderer: WebCore.RenderLayerModelObject?) {
        assert(!mapping.isEmpty)

        while let lastIndex = mapping.indices.last,
            !WebCore.RenderObject.isSameRenderer(mapping[lastIndex].renderer, ancestorRenderer)
        {
            let removed = mapping.removeLast()
            stepRemoved(removed)
        }
    }

    mutating func popMappingsToAncestor(_ ancestorLayer: WebCore.RenderLayer?) {
        let ancestorRenderer: WebCore.RenderLayerModelObject? = ancestorLayer?.renderer()
        popMappingsToAncestor(ancestorRenderer)
    }

    private mutating func stepInserted(
        isRenderView: Bool,
        offset: WebCore.LayoutSize,
        isNonUniform: Bool,
        hasStepTransform: Bool,
        isFixedPosition: Bool
    ) {
        // RenderView's offset, is only applied when we have fixed-positions.
        if !isRenderView {
            accumulatedOffset = accumulatedOffset + offset
        }

        if isNonUniform {
            nonUniformStepsCount += 1
        }

        if hasStepTransform {
            transformedStepsCount += 1
        }

        if isFixedPosition {
            fixedStepsCount += 1
        }
    }

    private mutating func stepRemoved(_ step: Step) {
        // RenderView's offset, is only applied when we have fixed-positions.
        if !(step.renderer?.isRenderView() ?? false) {
            accumulatedOffset = accumulatedOffset - step.offset
        }

        if step.isNonUniform {
            assert(nonUniformStepsCount > 0)
            nonUniformStepsCount -= 1
        }

        if step.transformIndex >= 0 {
            assert(transformedStepsCount > 0)
            transformedStepsCount -= 1
            if transformedStepsCount == 0 {
                transforms.removeAll(keepingCapacity: true)
                freeTransformIndices.removeAll(keepingCapacity: true)
            } else if Int(step.transformIndex) == transforms.count - 1 {
                transforms.removeLast()
            } else {
                freeTransformIndices.append(step.transformIndex)
            }
        }

        if step.isFixedPosition {
            assert(fixedStepsCount > 0)
            fixedStepsCount -= 1
        }
    }
}

extension RenderGeometryMapStorage: CustomReflectable {
    var customMirror: Mirror {
        Mirror(self, children: [])
    }
}

private func canMapBetweenRenderersViaLayers(
    _ renderer: WebCore.RenderLayerModelObject,
    _ ancestor: WebCore.RenderLayerModelObject
) -> Bool {
    var current: WebCore.RenderElement? = renderer
    while let element = current {
        let renderObject: WebCore.RenderObject = element
        if element.isFixedPositioned() || element.writingMode().isBlockFlipped() {
            return false
        }

        if renderObject.hasTransformOrPerspective() {
            return false
        }

        if renderObject.isRenderFragmentedFlow() {
            return false
        }

        if renderObject.isLegacyRenderSVGRoot() {
            return false
        }

        if WebCore.RenderObject.isSameRenderer(renderObject, ancestor) {
            break
        }

        current = parentRendererOfRenderObject(renderObject)
    }

    return true
}

// Private main-thread registry of active C++ RenderGeometryMap instances.
@MainActor
private final class RenderGeometryMapRegistry {
    static let shared = RenderGeometryMapRegistry()

    private struct Slot {
        var generation: UInt32 = 1
        var occupied: Bool = false
        var storage = RenderGeometryMapStorage(empty: ())
    }

    private var slots: [Slot] = []

    private init() {}

    private static func packHandle(index: Int, generation: UInt32) -> UInt64 {
        (UInt64(generation) << 32) | UInt64(UInt32(index))
    }

    private static func unpackHandle(_ handle: UInt64) -> (index: Int, generation: UInt32) {
        let index = Int(UInt32(truncatingIfNeeded: handle))
        let generation = UInt32(handle >> 32)
        return (index, generation)
    }

    private func validatedSlotIndex(for handle: UInt64) -> Int {
        let (index, generation) = Self.unpackHandle(handle)
        precondition(generation != 0 && index < slots.count, "RenderGeometryMap: invalid handle")
        precondition(slots[index].generation == generation, "RenderGeometryMap: stale handle")
        precondition(slots[index].occupied, "RenderGeometryMap: handle already destroyed")
        return index
    }

    private func allocateSlot(with storage: inout RenderGeometryMapStorage) -> UInt64 {
        for index in slots.indices where !slots[index].occupied && slots[index].generation != 0 {
            slots[index].occupied = true
            swap(&slots[index].storage, &storage)
            return Self.packHandle(index: index, generation: slots[index].generation)
        }
        precondition(slots.count < Int(UInt32.max), "RenderGeometryMap: registry capacity exhausted")
        let index = slots.count
        slots.append(Slot(generation: 1, occupied: true, storage: RenderGeometryMapStorage(empty: ())))
        swap(&slots[index].storage, &storage)
        return Self.packHandle(index: index, generation: 1)
    }

    private func releaseSlot(_ index: Int) {
        slots[index].occupied = false
        if slots[index].generation == UInt32.max {
            slots[index].generation = 0
        } else {
            slots[index].generation += 1
        }
    }

    func withBorrowedStorage(_ storage: inout RenderGeometryMapStorage, _ body: (UInt64) -> Void) {
        let handle = allocateSlot(with: &storage)
        defer {
            let index = validatedSlotIndex(for: handle)
            swap(&slots[index].storage, &storage)
            releaseSlot(index)
        }
        body(handle)
    }

    func create(_ rawFlags: UInt8) -> UInt64 {
        var storage = RenderGeometryMapStorage(flags: rawFlags)
        return allocateSlot(with: &storage)
    }

    func destroy(_ handle: UInt64) {
        let index = validatedSlotIndex(for: handle)
        slots[index].storage = RenderGeometryMapStorage(empty: ())
        releaseSlot(index)
    }

    func mapCoordinatesFlags(_ handle: UInt64) -> UInt8 {
        let index = validatedSlotIndex(for: handle)
        return slots[index].storage.mapCoordinatesFlagsRaw
    }

    func mapPointToContainer(
        _ handle: UInt64,
        _ point: WebCore.FloatPoint,
        _ container: WebCore.RenderLayerModelObject?
    ) -> WebCore.FloatPoint {
        let index = validatedSlotIndex(for: handle)
        return slots[index].storage.mapToContainer(point, container)
    }

    func mapRectToContainer(
        _ handle: UInt64,
        _ rect: WebCore.FloatRect,
        _ container: WebCore.RenderLayerModelObject?
    ) -> WebCore.FloatQuad {
        let index = validatedSlotIndex(for: handle)
        return slots[index].storage.mapToContainer(rect, container)
    }

    func pushMappingsToAncestorElement(
        _ handle: UInt64,
        _ rendererArg: WebCore.RenderElement?,
        _ ancestorRenderer: WebCore.RenderLayerModelObject?
    ) {
        let startIndex = validatedSlotIndex(for: handle)
        let previousInsertionPosition = slots[startIndex].storage.beginInsertion()
        let mappingStartIndex = slots[startIndex].storage.currentMappingCount
        defer {
            let endIndex = validatedSlotIndex(for: handle)
            slots[endIndex].storage.endInsertion(previousInsertionPosition)
        }

        var appendingForReverse = true
        var renderer = rendererArg
        while let current = renderer {
            if current.isSVGRenderer() || current.isRenderFragmentedFlow() {
                if appendingForReverse {
                    let revIndex = validatedSlotIndex(for: handle)
                    slots[revIndex].storage.reverseAppendedSteps(from: mappingStartIndex)
                    appendingForReverse = false
                }
                renderer = WebCore.RenderGeometryMapBridge.pushMappingToContainer(handle, current, ancestorRenderer)
            } else {
                let index = validatedSlotIndex(for: handle)
                renderer = slots[index].storage.pushNonSVGMappingToContainer(current, ancestorRenderer, appendToEnd: appendingForReverse)
            }
            if renderer == nil || WebCore.RenderObject.isSameRenderer(renderer, ancestorRenderer) {
                break
            }
        }

        if appendingForReverse {
            let revIndex = validatedSlotIndex(for: handle)
            slots[revIndex].storage.reverseAppendedSteps(from: mappingStartIndex)
        }

        let checkIndex = validatedSlotIndex(for: handle)
        assert(slots[checkIndex].storage.isEmpty() || slots[checkIndex].storage.firstRendererIsRenderView())
    }

    func pushMappingsToAncestorLayer(
        _ handle: UInt64,
        _ layerArg: WebCore.RenderLayer?,
        _ ancestorLayer: WebCore.RenderLayer?,
        _ respectTransforms: Bool
    ) {
        guard let layerArg else {
            return
        }

        guard let ancestorLayer else {
            let startIndex = validatedSlotIndex(for: handle)
            assert(slots[startIndex].storage.isEmpty())
            pushMappingsToAncestorElement(handle, layerArg.renderer().view(), nil)

            let insertIndex = validatedSlotIndex(for: handle)
            let previousInsertionPosition = slots[insertIndex].storage.beginInsertion()
            defer {
                let endIndex = validatedSlotIndex(for: handle)
                slots[endIndex].storage.endInsertion(previousInsertionPosition)
            }

            var layer = layerArg
            while let parent = layer.parent() {
                pushMappingsToAncestorLayer(handle, layer, parent, respectTransforms)
                layer = parent
            }
            let checkIndex = validatedSlotIndex(for: handle)
            assert(slots[checkIndex].storage.firstRendererIsRenderView())
            return
        }

        let flagsIndex = validatedSlotIndex(for: handle)
        let previousFlags = slots[flagsIndex].storage.beginFlags(respectTransforms)
        defer {
            let endIndex = validatedSlotIndex(for: handle)
            slots[endIndex].storage.endFlags(previousFlags)
        }

        let renderer = layerArg.renderer()

        // We have to visit all the renderers to detect flipped blocks. This might defeat the gains
        // from mapping via layers.
        if canMapBetweenRenderersViaLayers(renderer, ancestorLayer.renderer()) {
            let layerOffset = layerArg.offsetFromAncestor(ancestorLayer, WebCore.RenderLayer.DontAdjustForColumns)

            // The RenderView must be pushed first.
            let emptyIndex = validatedSlotIndex(for: handle)
            if slots[emptyIndex].storage.isEmpty() {
                assert(ancestorLayer.renderer().isRenderView())
                pushMappingsToAncestorElement(handle, ancestorLayer.renderer(), nil)
            }

            let pushIndex = validatedSlotIndex(for: handle)
            let previousInsertionPosition = slots[pushIndex].storage.beginInsertion()
            defer {
                let endIndex = validatedSlotIndex(for: handle)
                slots[endIndex].storage.endInsertion(previousInsertionPosition)
            }
            slots[pushIndex].storage
                .push(
                    renderer,
                    layerOffset,
                    accumulatingTransform: true,
                    isNonUniform: false,
                    isFixedPosition: false,
                    hasTransform: false
                )
            return
        }

        let ancestorRenderer = ancestorLayer.renderer()
        pushMappingsToAncestorElement(handle, renderer, ancestorRenderer)
    }

    func popMappingsToAncestorLayer(_ handle: UInt64, _ ancestorLayer: WebCore.RenderLayer?) {
        let index = validatedSlotIndex(for: handle)
        slots[index].storage.popMappingsToAncestor(ancestorLayer)
    }

    func popMappingsToAncestorElement(_ handle: UInt64, _ ancestorRenderer: WebCore.RenderLayerModelObject?) {
        let index = validatedSlotIndex(for: handle)
        slots[index].storage.popMappingsToAncestor(ancestorRenderer)
    }

    func pushOffset(
        _ handle: UInt64,
        _ renderer: WebCore.RenderObject?,
        _ offsetFromContainer: WebCore.LayoutSize,
        _ accumulatingTransform: Bool,
        _ isNonUniform: Bool,
        _ isFixedPosition: Bool,
        _ hasTransform: Bool
    ) {
        let index = validatedSlotIndex(for: handle)
        slots[index].storage
            .push(
                renderer,
                offsetFromContainer,
                accumulatingTransform: accumulatingTransform,
                isNonUniform: isNonUniform,
                isFixedPosition: isFixedPosition,
                hasTransform: hasTransform
            )
    }

    func pushTransform(
        _ handle: UInt64,
        _ renderer: WebCore.RenderObject?,
        _ transform: WebCore.TransformationMatrix,
        _ accumulatingTransform: Bool,
        _ isNonUniform: Bool,
        _ isFixedPosition: Bool,
        _ hasTransform: Bool
    ) {
        let index = validatedSlotIndex(for: handle)
        slots[index].storage
            .push(
                renderer,
                transform,
                accumulatingTransform: accumulatingTransform,
                isNonUniform: isNonUniform,
                isFixedPosition: isFixedPosition,
                hasTransform: hasTransform
            )
    }

    func pushView(
        _ handle: UInt64,
        _ view: WebCore.RenderObject?,
        _ scrollOffset: WebCore.LayoutSize,
        _ hasTransform: Bool,
        _ transform: WebCore.TransformationMatrix
    ) {
        let index = validatedSlotIndex(for: handle)
        slots[index].storage.pushView(view, scrollOffset, hasTransform ? transform : nil)
    }

    func pushRenderFragmentedFlow(_ handle: UInt64, _ fragmentedFlow: WebCore.RenderObject?) {
        let index = validatedSlotIndex(for: handle)
        slots[index].storage.pushRenderFragmentedFlow(fragmentedFlow)
    }
}

// WebCore.RenderGeometryMapBridge names this file in SWIFT_PRIVATE_FILEID: only this file can
// implement and access its private static Swift bridge methods.
extension WebCore.RenderGeometryMapBridge {
    fileprivate static func pushMappingToContainer(
        _ handle: UInt64,
        _ renderer: WebCore.RenderElement,
        _ ancestorRenderer: WebCore.RenderLayerModelObject?
    ) -> WebCore.RenderElement? {
        callPushMappingToContainer(handle, renderer, ancestorRenderer)
    }

    fileprivate static func mapLocalToContainer(
        _ renderer: WebCore.RenderObject,
        _ container: WebCore.RenderLayerModelObject?,
        _ transformState: WebCore.TransformStateView,
        _ rawFlags: UInt8
    ) {
        mapRendererLocalToContainer(renderer, container, transformState, rawFlags)
    }

    /// Creates a new Swift-backed geometry map and returns its generational registry handle.
    @cxx
    @implementation
    @MainActor
    public static func swiftCreate(_ rawFlags: UInt8) -> UInt64 {
        RenderGeometryMapRegistry.shared.create(rawFlags)
    }

    /// Destroys the geometry map identified by `handle`.
    @cxx
    @implementation
    @MainActor
    public static func swiftDestroy(_ handle: UInt64) {
        RenderGeometryMapRegistry.shared.destroy(handle)
    }

    /// Returns the raw `MapCoordinatesMode` flags for `handle`.
    @cxx
    @implementation
    @MainActor
    public static func swiftMapCoordinatesFlags(_ handle: UInt64) -> UInt8 {
        RenderGeometryMapRegistry.shared.mapCoordinatesFlags(handle)
    }

    /// Maps a point into the coordinate space of `container`.
    @cxx
    @implementation
    @MainActor
    public static func swiftMapPointToContainer(
        _ handle: UInt64,
        _ point: WebCore.FloatPoint,
        _ container: WebCore.RenderLayerModelObject?
    ) -> WebCore.FloatPoint {
        RenderGeometryMapRegistry.shared.mapPointToContainer(handle, point, container)
    }

    /// Maps a rectangle into the coordinate space of `container`.
    @cxx
    @implementation
    @MainActor
    public static func swiftMapRectToContainer(
        _ handle: UInt64,
        _ rect: WebCore.FloatRect,
        _ container: WebCore.RenderLayerModelObject?
    ) -> WebCore.FloatQuad {
        RenderGeometryMapRegistry.shared.mapRectToContainer(handle, rect, container)
    }

    /// Pushes mappings from `layer` up to `ancestorLayer`.
    @cxx
    @implementation
    @MainActor
    public static func swiftPushMappingsToAncestorLayer(
        _ handle: UInt64,
        _ layer: WebCore.RenderLayer?,
        _ ancestorLayer: WebCore.RenderLayer?,
        _ respectTransforms: Bool
    ) {
        RenderGeometryMapRegistry.shared.pushMappingsToAncestorLayer(handle, layer, ancestorLayer, respectTransforms)
    }

    /// Pops mappings up to `ancestorLayer`.
    @cxx
    @implementation
    @MainActor
    public static func swiftPopMappingsToAncestorLayer(
        _ handle: UInt64,
        _ ancestorLayer: WebCore.RenderLayer?
    ) {
        RenderGeometryMapRegistry.shared.popMappingsToAncestorLayer(handle, ancestorLayer)
    }

    /// Pushes mappings from `renderer` up to `ancestorRenderer`.
    @cxx
    @implementation
    @MainActor
    public static func swiftPushMappingsToAncestorElement(
        _ handle: UInt64,
        _ renderer: WebCore.RenderElement?,
        _ ancestorRenderer: WebCore.RenderLayerModelObject?
    ) {
        RenderGeometryMapRegistry.shared.pushMappingsToAncestorElement(handle, renderer, ancestorRenderer)
    }

    /// Pops mappings up to `ancestorRenderer`.
    @cxx
    @implementation
    @MainActor
    public static func swiftPopMappingsToAncestorElement(
        _ handle: UInt64,
        _ ancestorRenderer: WebCore.RenderLayerModelObject?
    ) {
        RenderGeometryMapRegistry.shared.popMappingsToAncestorElement(handle, ancestorRenderer)
    }

    /// Pushes an offset step for `renderer`.
    @cxx
    @implementation
    @MainActor
    public static func swiftPushOffset(
        _ handle: UInt64,
        _ renderer: WebCore.RenderObject?,
        _ offsetFromContainer: WebCore.LayoutSize,
        _ accumulatingTransform: Bool,
        _ isNonUniform: Bool,
        _ isFixedPosition: Bool,
        _ hasTransform: Bool
    ) {
        RenderGeometryMapRegistry.shared.pushOffset(
            handle,
            renderer,
            offsetFromContainer,
            accumulatingTransform,
            isNonUniform,
            isFixedPosition,
            hasTransform
        )
    }

    /// Pushes a transform step for `renderer`.
    @cxx
    @implementation
    @MainActor
    public static func swiftPushTransform(
        _ handle: UInt64,
        _ renderer: WebCore.RenderObject?,
        _ transform: WebCore.TransformationMatrix,
        _ accumulatingTransform: Bool,
        _ isNonUniform: Bool,
        _ isFixedPosition: Bool,
        _ hasTransform: Bool
    ) {
        RenderGeometryMapRegistry.shared.pushTransform(
            handle,
            renderer,
            transform,
            accumulatingTransform,
            isNonUniform,
            isFixedPosition,
            hasTransform
        )
    }

    /// Pushes the root `RenderView` step.
    @cxx
    @implementation
    @MainActor
    public static func swiftPushView(
        _ handle: UInt64,
        _ view: WebCore.RenderObject?,
        _ scrollOffset: WebCore.LayoutSize,
        _ hasTransform: Bool,
        _ transform: WebCore.TransformationMatrix
    ) {
        RenderGeometryMapRegistry.shared.pushView(handle, view, scrollOffset, hasTransform, transform)
    }

    /// Pushes a `RenderFragmentedFlow` step.
    @cxx
    @implementation
    @MainActor
    public static func swiftPushRenderFragmentedFlow(
        _ handle: UInt64,
        _ fragmentedFlow: WebCore.RenderObject?
    ) {
        RenderGeometryMapRegistry.shared.pushRenderFragmentedFlow(handle, fragmentedFlow)
    }
}
