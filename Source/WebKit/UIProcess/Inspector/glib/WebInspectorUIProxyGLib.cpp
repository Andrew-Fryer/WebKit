/*
 * Copyright (C) 2026 Igalia S.L.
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

#include "config.h"
#include "WebInspectorUIProxyGLib.h"

#include "WebKit-Swift.h"
#include <wtf/glib/GUniquePtr.h>
#include <wtf/glib/WTFGType.h>

namespace WebKit {

struct PlatformSaveData {
    Vector<char> data;
};
WEBKIT_DEFINE_ASYNC_DATA_STRUCT(PlatformSaveData)

using PlatformSaveDataPtr = std::unique_ptr<PlatformSaveData, decltype(&destroyPlatformSaveData)>;

static void fileReplaceContentsCallback(GObject* sourceObject, GAsyncResult* result, gpointer userData)
{
    PlatformSaveDataPtr data(static_cast<PlatformSaveData*>(userData), destroyPlatformSaveData);
    GFile* file = G_FILE(sourceObject);

    WTF::GUniqueOutPtr<GError> error;
    if (!g_file_replace_contents_finish(file, result, nullptr, &error.outPtr()))
        LOG_ERROR("Error replacing contents to file %s: %s", g_file_get_path(file), error->message);
}

// FIXME: Move GFile async callback registration to Swift when GLib C callback interop avoids UnsafeRawPointer.
void platformSaveDataToFile(GRefPtr<GFile>&& file, const String& content, bool base64Encoded)
{
    auto payload = WebKit::inspectorPrepareSavePayload(content, base64Encoded, false);
    if (!payload.isValid())
        return;

    PlatformSaveDataPtr platformSaveData(createPlatformSaveData(), destroyPlatformSaveData);
    uint64_t dataLength = payload.byteCount();
    platformSaveData->data.reserveInitialCapacity(static_cast<size_t>(dataLength));
    for (uint64_t i = 0; i < dataLength; ++i)
        platformSaveData->data.append(static_cast<char>(payload.byteAt(i)));

    g_file_replace_contents_async(file.get(), platformSaveData->data.span().data(), static_cast<size_t>(dataLength), nullptr, false,
        G_FILE_CREATE_NONE, nullptr, fileReplaceContentsCallback, platformSaveData.release());
}

} // namespace WebKit
