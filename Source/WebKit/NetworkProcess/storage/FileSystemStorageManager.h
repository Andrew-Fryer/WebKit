/*
 * Copyright (C) 2021 Apple Inc. All rights reserved.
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

#include "Connection.h"
#include "FileSystemStorageHandle.h"
#include "SwiftStateKey.h"
#include <WebCore/ClientOrigin.h>
#include <WebCore/FileSystemHandleGlobalIdentifier.h>
#include <WebCore/FileSystemHandleIdentifier.h>
#include <WebCore/FileSystemHandleRecord.h>
#include <WebCore/FileSystemWritableFileStreamIdentifier.h>
#include <wtf/RefCountedAndCanMakeWeakPtr.h>
#include <wtf/TZoneMalloc.h>
#include <wtf/WorkQueue.h>

namespace WebKit {

class FileSystemStorageHandle;
class FileSystemStorageHandleRegistry;

class SWIFT_PRIVATE_FILEID("WebKit/FileSystemStorageManager.swift") FileSystemStorageManager final : public RefCountedAndCanMakeWeakPtr<FileSystemStorageManager>, public SwiftStateKey {
    WTF_MAKE_TZONE_ALLOCATED(FileSystemStorageManager);
public:
    using QuotaCheckFunction = Function<void(uint64_t spaceRequested, CompletionHandler<void(bool)>&&)>;
    static Ref<FileSystemStorageManager> create(WorkQueue&, String&& path, FileSystemStorageHandleRegistry&, const WebCore::ClientOrigin&, QuotaCheckFunction&&);
    ~FileSystemStorageManager();

    NODELETE bool isActive() const;
    uint64_t allocatedUnusedCapacity() const;
    const String& rootPath() const LIFETIME_BOUND { return m_path; }
    void connectionClosed(IPC::Connection::UniqueID);

    std::optional<Vector<WebCore::FileSystemHandleRecord>> lookupHandles(Vector<WebCore::FileSystemHandleGlobalIdentifier>);
    void registerPersistedHandlesAndAddReferences(Vector<WebCore::FileSystemHandleRecord>);

private:
    FileSystemStorageManager(WorkQueue&, String&& path, FileSystemStorageHandleRegistry&, const WebCore::ClientOrigin&, QuotaCheckFunction&&);
    void initializeState();
    static void closeAndDestroyState(uint64_t swiftKey);
    // Swift does not reach the queue through m_queue's Ref; it checks the queue is current with this.
    WorkQueue& workQueue() const WTF_RETURNS_CAPABILITY(m_queue.get()) { return m_queue; }

    // Swift does not import HashMap's add, a template.
    void addHandle(FileSystemStorageHandle&);
    // Swift infers m_handles' HashMap unsafe in some builds and safe in others, so it reaches the map only through these.
    FileSystemStorageHandle* handle(WebCore::FileSystemHandleIdentifier) const;
    RefPtr<FileSystemStorageHandle> removeHandle(WebCore::FileSystemHandleIdentifier);
    // Swift cannot name WebFileSystemStorageConnection's message classes, which have no CxxSenders.
    static void sendInvalidateAccessHandle(IPC::Connection::UniqueID, WebCore::FileSystemSyncAccessHandleIdentifier);
    static void sendInvalidateWritable(IPC::Connection::UniqueID, WebCore::FileSystemWritableFileStreamIdentifier);

    String m_path;
    WebCore::ClientOrigin m_origin;
    WeakPtr<FileSystemStorageHandleRegistry> m_registry;
    QuotaCheckFunction m_quotaCheckFunction;
    HashMap<WebCore::FileSystemHandleIdentifier, Ref<FileSystemStorageHandle>> m_handles;
    const Ref<WorkQueue> m_queue;
};

} // namespace WebKit
