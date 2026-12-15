/*
 * Copyright (C) 2026 Apple Inc. All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 * 1. Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in the
 *    documentation and/or other materials provided with the distribution.
 *
 * THIS SOFTWARE IS PROVIDED BY APPLE INC. AND ITS CONTRIBUTORS ``AS IS''
 * AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO,
 * THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR
 * PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL APPLE INC. OR ITS CONTRIBUTORS
 * BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
 * CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
 * SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
 * INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
 * CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
 * ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF
 * THE POSSIBILITY OF SUCH DAMAGE.
 */

#pragma once

#if ENABLE(GPU_PROCESS_MODEL) && ENABLE(GPU_PROCESS_WEBGPU_SWIFT)

#include "MessageNames.h"
#include "ModelTypes.h"
#include "RemoteImageBufferSet.h"
#include "StreamServerConnection.h"
#include "SwiftReceiverOwner.h"
#include <IOSurface/IOSurfaceRef.h>
#include <WebCore/SharedBuffer.h>
#include <wtf/MachSendRight.h>
#include <wtf/Vector.h>

#ifdef __OBJC__
#include <wtf/BlockPtr.h>
#include <wtf/cocoa/SpanCocoa.h>
#include <wtf/cocoa/VectorCocoa.h>
#endif

// The names under which the model code's Swift, in both processes, sees the vectors in the model messages.
// FIXME: (rdar://170854276) Swift takes a C++ class template instantiation only by a name an alias gives it.
namespace WTF {
using VectorMachSendRight = Vector<MachSendRight>;
}

namespace WebModel {
using VectorUpdateMeshDescriptor = Vector<UpdateMeshDescriptor>;
using VectorTypedResourceId = Vector<TypedResourceId>;
using VectorUpdateTextureDescriptor = Vector<UpdateTextureDescriptor>;
using VectorUpdateMaterialDescriptor = Vector<UpdateMaterialDescriptor>;
#if ENABLE(SPATIAL_PORTAL)
using VectorPortalContentSource = Vector<PortalContentSource>;
#endif
using VectorInputOutput = Vector<InputOutput>;
using VectorString = Vector<String>;
using OptionSetTextureUsage = OptionSet<::WebGPU::TextureUsage>;
using VectorFloat3 = Vector<Float3>;
#if ENABLE(SPATIAL_PORTAL)
using VectorUInt64 = Vector<uint64_t>;
#endif

// FIXME: Swift has no initializer for a std::variant.
inline NumberOrString makeNumberOrString(const String& value) { return NumberOrString { value }; }
inline NumberOrString makeNumberOrString(double value) { return NumberOrString { value }; }

// FIXME: Swift imports BlendShapeData's Vector<Vector<Float3>> members as unsafe.
inline void appendPositionOffsets(BlendShapeData& data, VectorFloat3&& offsets) { data.positionOffsets.append(WTF::move(offsets)); }
inline void appendNormalOffsets(BlendShapeData& data, VectorFloat3&& offsets) { data.normalOffsets.append(WTF::move(offsets)); }

#ifdef __OBJC__
// FIXME: Swift has no safe std::span from a Data; the loader's bytes cross as an NSData.
inline Vector<uint8_t> makeByteVector(NSData *data) { return makeVector(data); }
inline std::optional<WebCore::SharedMemoryHandle> makeImageAssetDataHandle(NSData *data) { return WebCore::SharedMemoryHandle::createCopy(span(data), WebCore::SharedMemoryProtection::ReadOnly); }
#endif

// WebMesh's reads of a ConstantContainer's values and BlendShapeData's nested vectors.
// FIXME: Swift cannot read a Vector of Vectors without unsafe.
inline size_t constantValueCount(const ConstantContainer& container) { return container.constantValues.size(); }
inline bool constantValueIsString(const ConstantContainer& container, size_t index) { return std::holds_alternative<String>(container.constantValues.at(index)); }
inline String constantStringValue(const ConstantContainer& container, size_t index)
{
    auto* value = std::get_if<String>(&container.constantValues.at(index));
    return value ? *value : String();
}
inline double constantNumberValue(const ConstantContainer& container, size_t index)
{
    auto* value = std::get_if<double>(&container.constantValues.at(index));
    return value ? *value : 0;
}
inline size_t blendShapePositionOffsetCount(const BlendShapeData& data) { return data.positionOffsets.size(); }
inline Vector<Float3> blendShapePositionOffsets(const BlendShapeData& data, size_t index) { return data.positionOffsets.at(index); }
inline size_t blendShapeNormalOffsetCount(const BlendShapeData& data) { return data.normalOffsets.size(); }
inline Vector<Float3> blendShapeNormalOffsets(const BlendShapeData& data, size_t index) { return data.normalOffsets.at(index); }
inline size_t vertexDataCount(const UpdateMeshDescriptor& descriptor) { return descriptor.vertexData.size(); }

// The mapping of an image asset's bytes, which stays mapped while the span of it is read.
class MappedImageAssetBytes {
public:
    explicit MappedImageAssetBytes(const ImageAsset& asset)
        : m_memory(asset.dataHandle ? WebCore::SharedMemory::map(WebCore::SharedMemory::Handle(*asset.dataHandle), WebCore::SharedMemory::Protection::ReadOnly) : nullptr)
    {
    }

#ifdef __OBJC__
    // The mapping as an NSData around it without a copy: it keeps the mapping until it is released.
    NSData * WTF_NULLABLE nsData() const
    {
        if (!m_memory)
            return nil;
        auto bytes = m_memory->mutableSpan();
        return adoptNS([[NSData alloc] initWithBytesNoCopy:bytes.data() length:bytes.size() deallocator:makeBlockPtr([memory = m_memory](void*, NSUInteger) { }).get()]).autorelease();
    }
#endif

private:
    RefPtr<WebCore::SharedMemory> m_memory;
};

// What RemoteMesh's checks read of an update without copying its optional deformation data.
// FIXME: Swift copies an imported std::optional's payload to read it.
inline bool hasDeformationData(const UpdateMeshDescriptor& update)
{
    return !!update.deformationData;
}

inline bool imageAssetHasByteCount(const ImageAsset& asset, size_t byteCount)
{
    return asset.dataHandle && asset.dataHandle->size() == byteCount;
}

// A send right of its own to a render buffer's surface, as IOSurface::createSendRight() makes it.
// FIXME: Swift calls MachSendRight::adopt on a port from IOSurfaceCreateMachPort only as unsafe.
inline void appendSurfaceSendRight(Vector<MachSendRight>& rights, IOSurfaceRef WTF_NONNULL surface)
{
    rights.append(MachSendRight::adopt(IOSurfaceCreateMachPort(surface)));
}

#if ENABLE(SPATIAL_PORTAL)
// FIXME: Swift imports Vector as not Equatable.
inline bool portalContentSourcesEqual(const Vector<PortalContentSource>& a, const Vector<PortalContentSource>& b)
{
    return a == b;
}

// The identifiers of the buffers of a portal content source that the mesh has mapped, oldest first, which
// frontBufferSurfaceForExternalRead() reads.
// FIXME: Swift imports Vector::first() and Vector::removeAt() as unsafe.
inline uint64_t takeFirstMappedBuffer(Vector<uint64_t>& buffers)
{
    auto first = buffers.first();
    buffers.removeAt(0);
    return first;
}

#if HAVE(IOSURFACE)
#if ENABLE(GPU_PROCESS_IMAGE_BUFFER_SET_SWIFT)
inline IOSurfaceRef WTF_NULLABLE portalContentSurface(const WebKit::ImageBufferSetExternalReadResult&) CF_RETURNS_NOT_RETAINED;
inline IOSurfaceRef WTF_NULLABLE portalContentSurface(const WebKit::ImageBufferSetExternalReadResult& result)
{
    return result.surface.get();
}
#else
inline IOSurfaceRef WTF_NULLABLE portalContentSurface(const WebKit::RemoteImageBufferSet::ExternalReadResult&) CF_RETURNS_NOT_RETAINED;
inline IOSurfaceRef WTF_NULLABLE portalContentSurface(const WebKit::RemoteImageBufferSet::ExternalReadResult& result)
{
    return result.surface.get();
}
#endif
#endif
#endif
}

namespace WebKit {

// On the main thread, before the owner starts, as the receiver of a GPU's WebGPU messages starts: the Swift
// RemoteGPUModel receives its messages on the owner's stream connection until the connection goes.
template<typename ForwarderRef>
bool startReceivingGPUModelMessages(IPC::SwiftReceiverOwner& owner, const ForwarderRef& forwarder, uint64_t identifier)
{
    RefPtr streamConnection = owner.streamConnection();
    return streamConnection && IPC::tryStartReceivingSwiftMessages(*streamConnection, forwarder, IPC::ReceiverName::RemoteGPUModel, identifier);
}

}

#endif
