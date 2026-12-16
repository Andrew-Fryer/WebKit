set_property(DIRECTORY . PROPERTY FOLDER "WebCore")

include(Headers.cmake)
include(WebCoreMacros.cmake)

add_subdirectory(PAL/pal)

list(APPEND WebCore_UNIFIED_SOURCE_LIST_FILES
    "Sources.txt"
)

set(WebCore_PRIVATE_INCLUDE_DIRECTORIES
    "${CMAKE_BINARY_DIR}"
    "${WebCore_PRIVATE_FRAMEWORK_HEADERS_DIR}"
    "${WebCore_DERIVED_SOURCES_DIR}"
    "${WEBCORE_DIR}"
    "${WEBCORE_DIR}/Modules/ShapeDetection"
    "${WEBCORE_DIR}/Modules/ShapeDetection/Interfaces"
    "${WEBCORE_DIR}/Modules/WebGPU"
    "${WEBCORE_DIR}/Modules/airplay"
    "${WEBCORE_DIR}/Modules/applepay"
    "${WEBCORE_DIR}/Modules/applepay/paymentrequest"
    "${WEBCORE_DIR}/Modules/applicationmanifest"
    "${WEBCORE_DIR}/Modules/async-clipboard"
    "${WEBCORE_DIR}/Modules/audiosession"
    "${WEBCORE_DIR}/Modules/badge"
    "${WEBCORE_DIR}/Modules/beacon"
    "${WEBCORE_DIR}/Modules/cache"
    "${WEBCORE_DIR}/Modules/compression"
    "${WEBCORE_DIR}/Modules/contact-picker"
    "${WEBCORE_DIR}/Modules/cookie-store"
    "${WEBCORE_DIR}/Modules/credentialmanagement"
    "${WEBCORE_DIR}/Modules/device-posture"
    "${WEBCORE_DIR}/Modules/documentpip"
    "${WEBCORE_DIR}/Modules/encryptedmedia"
    "${WEBCORE_DIR}/Modules/encryptedmedia/legacy"
    "${WEBCORE_DIR}/Modules/entriesapi"
    "${WEBCORE_DIR}/Modules/fetch"
    "${WEBCORE_DIR}/Modules/filesystem"
    "${WEBCORE_DIR}/Modules/geolocation"
    "${WEBCORE_DIR}/Modules/highlight"
    "${WEBCORE_DIR}/Modules/identity"
    "${WEBCORE_DIR}/Modules/identity/dummy"
    "${WEBCORE_DIR}/Modules/identity/protocols"
    "${WEBCORE_DIR}/Modules/identity/protocols/ISO18013"
    "${WEBCORE_DIR}/Modules/identity/protocols/openid"
    "${WEBCORE_DIR}/Modules/indexeddb"
    "${WEBCORE_DIR}/Modules/indexeddb/client"
    "${WEBCORE_DIR}/Modules/indexeddb/server"
    "${WEBCORE_DIR}/Modules/indexeddb/shared"
    "${WEBCORE_DIR}/Modules/mediacapabilities"
    "${WEBCORE_DIR}/Modules/mediacontrols"
    "${WEBCORE_DIR}/Modules/mediarecorder"
    "${WEBCORE_DIR}/Modules/mediasession"
    "${WEBCORE_DIR}/Modules/mediasource"
    "${WEBCORE_DIR}/Modules/mediastream"
    "${WEBCORE_DIR}/Modules/model-element"
    "${WEBCORE_DIR}/Modules/model-element/dummy"
    "${WEBCORE_DIR}/Modules/navigatorcontentutils"
    "${WEBCORE_DIR}/Modules/notifications"
    "${WEBCORE_DIR}/Modules/paymentrequest"
    "${WEBCORE_DIR}/Modules/permissions"
    "${WEBCORE_DIR}/Modules/pictureinpicture"
    "${WEBCORE_DIR}/Modules/plugins"
    "${WEBCORE_DIR}/Modules/phonenumberpossession"
    "${WEBCORE_DIR}/Modules/push-api"
    "${WEBCORE_DIR}/Modules/remoteplayback"
    "${WEBCORE_DIR}/Modules/reporting"
    "${WEBCORE_DIR}/Modules/screen-wake-lock"
    "${WEBCORE_DIR}/Modules/speech"
    "${WEBCORE_DIR}/Modules/storage"
    "${WEBCORE_DIR}/Modules/streams"
    "${WEBCORE_DIR}/Modules/system-preview"
    "${WEBCORE_DIR}/Modules/url-pattern"
    "${WEBCORE_DIR}/Modules/web-locks"
    "${WEBCORE_DIR}/Modules/webaudio"
    "${WEBCORE_DIR}/Modules/webauthn"
    "${WEBCORE_DIR}/Modules/webauthn/apdu"
    "${WEBCORE_DIR}/Modules/webauthn/cbor"
    "${WEBCORE_DIR}/Modules/webauthn/fido"
    "${WEBCORE_DIR}/Modules/webcodecs"
    "${WEBCORE_DIR}/Modules/webdatabase"
    "${WEBCORE_DIR}/Modules/webdriver"
    "${WEBCORE_DIR}/Modules/websockets"
    "${WEBCORE_DIR}/Modules/webtransport"
    "${WEBCORE_DIR}/Modules/webxr"
    "${WEBCORE_DIR}/accessibility"
    "${WEBCORE_DIR}/accessibility/isolatedtree"
    "${WEBCORE_DIR}/animation"
    "${WEBCORE_DIR}/automation"
    "${WEBCORE_DIR}/bindings"
    "${WEBCORE_DIR}/bindings/js"
    "${WEBCORE_DIR}/bridge"
    "${WEBCORE_DIR}/bridge/c"
    "${WEBCORE_DIR}/bridge/jsc"
    "${WEBCORE_DIR}/contentextensions"
    "${WEBCORE_DIR}/crypto"
    "${WEBCORE_DIR}/crypto/algorithms"
    "${WEBCORE_DIR}/crypto/keys"
    "${WEBCORE_DIR}/crypto/parameters"
    "${WEBCORE_DIR}/css"
    "${WEBCORE_DIR}/css/calc"
    "${WEBCORE_DIR}/css/deprecated-cssom"
    "${WEBCORE_DIR}/css/parser"
    "${WEBCORE_DIR}/css/query"
    "${WEBCORE_DIR}/css/typedom"
    "${WEBCORE_DIR}/css/typedom/color"
    "${WEBCORE_DIR}/css/typedom/numeric"
    "${WEBCORE_DIR}/css/typedom/transform"
    "${WEBCORE_DIR}/css/values"
    "${WEBCORE_DIR}/css/values/backgrounds"
    "${WEBCORE_DIR}/css/values/borders"
    "${WEBCORE_DIR}/css/values/color"
    "${WEBCORE_DIR}/css/values/color-adjust"
    "${WEBCORE_DIR}/css/values/content"
    "${WEBCORE_DIR}/css/values/counter-styles"
    "${WEBCORE_DIR}/css/values/easing"
    "${WEBCORE_DIR}/css/values/filter-effects"
    "${WEBCORE_DIR}/css/values/flexbox"
    "${WEBCORE_DIR}/css/values/fonts"
    "${WEBCORE_DIR}/css/values/grid"
    "${WEBCORE_DIR}/css/values/images"
    "${WEBCORE_DIR}/css/values/link-params"
    "${WEBCORE_DIR}/css/values/masking"
    "${WEBCORE_DIR}/css/values/motion"
    "${WEBCORE_DIR}/css/values/non-standard"
    "${WEBCORE_DIR}/css/values/primitives"
    "${WEBCORE_DIR}/css/values/shapes"
    "${WEBCORE_DIR}/css/values/sizing"
    "${WEBCORE_DIR}/css/values/text-decoration"
    "${WEBCORE_DIR}/cssjit"
    "${WEBCORE_DIR}/dom"
    "${WEBCORE_DIR}/dom/messageports"
    "${WEBCORE_DIR}/domjit"
    "${WEBCORE_DIR}/editing"
    "${WEBCORE_DIR}/fileapi"
    "${WEBCORE_DIR}/history"
    "${WEBCORE_DIR}/html"
    "${WEBCORE_DIR}/html/canvas"
    "${WEBCORE_DIR}/html/closewatcher"
    "${WEBCORE_DIR}/html/forms"
    "${WEBCORE_DIR}/html/parser"
    "${WEBCORE_DIR}/html/shadow"
    "${WEBCORE_DIR}/html/track"
    "${WEBCORE_DIR}/inspector"
    "${WEBCORE_DIR}/inspector/agents"
    "${WEBCORE_DIR}/inspector/agents/frame"
    "${WEBCORE_DIR}/inspector/agents/page"
    "${WEBCORE_DIR}/inspector/agents/worker"
    "${WEBCORE_DIR}/inspector/hooks"
    "${WEBCORE_DIR}/layout"
    "${WEBCORE_DIR}/layout/formattingContexts"
    "${WEBCORE_DIR}/layout/formattingContexts/block"
    "${WEBCORE_DIR}/layout/formattingContexts/flex"
    "${WEBCORE_DIR}/layout/formattingContexts/grid"
    "${WEBCORE_DIR}/layout/floats"
    "${WEBCORE_DIR}/layout/formattingContexts/inline"
    "${WEBCORE_DIR}/layout/formattingContexts/inline/display"
    "${WEBCORE_DIR}/layout/formattingContexts/inline/invalidation"
    "${WEBCORE_DIR}/layout/formattingContexts/inline/ruby"
    "${WEBCORE_DIR}/layout/formattingContexts/inline/text"
    "${WEBCORE_DIR}/layout/integration"
    "${WEBCORE_DIR}/layout/integration/flex"
    "${WEBCORE_DIR}/layout/integration/grid"
    "${WEBCORE_DIR}/layout/integration/inline"
    "${WEBCORE_DIR}/layout/layouttree"
    "${WEBCORE_DIR}/loader"
    "${WEBCORE_DIR}/loader/archive"
    "${WEBCORE_DIR}/loader/archive/mhtml"
    "${WEBCORE_DIR}/loader/cache"
    "${WEBCORE_DIR}/loader/icon"
    "${WEBCORE_DIR}/loader/images"
    "${WEBCORE_DIR}/loader/images/bitmap"
    "${WEBCORE_DIR}/loader/images/sizing"
    "${WEBCORE_DIR}/loader/images/svg"
    "${WEBCORE_DIR}/mathml"
    "${WEBCORE_DIR}/page"
    "${WEBCORE_DIR}/page/csp"
    "${WEBCORE_DIR}/page/scrolling"
    "${WEBCORE_DIR}/page/text-extraction"
    "${WEBCORE_DIR}/platform"
    "${WEBCORE_DIR}/platform/animation"
    "${WEBCORE_DIR}/platform/animation/values"
    "${WEBCORE_DIR}/platform/animation/values/paths"
    "${WEBCORE_DIR}/platform/animation/values/shapes"
    "${WEBCORE_DIR}/platform/audio"
    "${WEBCORE_DIR}/platform/encryptedmedia"
    "${WEBCORE_DIR}/platform/gamepad"
    "${WEBCORE_DIR}/platform/graphics"
    "${WEBCORE_DIR}/platform/graphics/cpu/arm"
    "${WEBCORE_DIR}/platform/graphics/displaylists"
    "${WEBCORE_DIR}/platform/graphics/filters"
    "${WEBCORE_DIR}/platform/graphics/filters/parameters"
    "${WEBCORE_DIR}/platform/graphics/controls"
    "${WEBCORE_DIR}/platform/graphics/iso"
    "${WEBCORE_DIR}/platform/graphics/opentype"
    "${WEBCORE_DIR}/platform/graphics/transforms"
    "${WEBCORE_DIR}/platform/mediacapabilities"
    "${WEBCORE_DIR}/platform/mediarecorder"
    "${WEBCORE_DIR}/platform/mediastream"
    "${WEBCORE_DIR}/platform/mediarecorder"
    "${WEBCORE_DIR}/platform/mock"
    "${WEBCORE_DIR}/platform/mock/mediasource"
    "${WEBCORE_DIR}/platform/network"
    "${WEBCORE_DIR}/platform/sql"
    "${WEBCORE_DIR}/platform/text"
    "${WEBCORE_DIR}/platform/xr"
    "${WEBCORE_DIR}/plugins"
    "${WEBCORE_DIR}/rendering"
    "${WEBCORE_DIR}/rendering/mathml"
    "${WEBCORE_DIR}/rendering/paint"
    "${WEBCORE_DIR}/rendering/shapes"
    "${WEBCORE_DIR}/rendering/style"
    "${WEBCORE_DIR}/rendering/svg"
    "${WEBCORE_DIR}/rendering/svg/legacy"
    "${WEBCORE_DIR}/rendering/updating"
    "${WEBCORE_DIR}/replay"
    "${WEBCORE_DIR}/storage"
    "${WEBCORE_DIR}/style"
    "${WEBCORE_DIR}/style/calc"
    "${WEBCORE_DIR}/style/computed"
    "${WEBCORE_DIR}/style/computed/data"
    "${WEBCORE_DIR}/style/values"
    "${WEBCORE_DIR}/style/values/align"
    "${WEBCORE_DIR}/style/values/anchor-position"
    "${WEBCORE_DIR}/style/values/animations"
    "${WEBCORE_DIR}/style/values/backgrounds"
    "${WEBCORE_DIR}/style/values/borders"
    "${WEBCORE_DIR}/style/values/box"
    "${WEBCORE_DIR}/style/values/break"
    "${WEBCORE_DIR}/style/values/color-adjust"
    "${WEBCORE_DIR}/style/values/color"
    "${WEBCORE_DIR}/style/values/contain"
    "${WEBCORE_DIR}/style/values/content"
    "${WEBCORE_DIR}/style/values/counter-styles"
    "${WEBCORE_DIR}/style/values/css2"
    "${WEBCORE_DIR}/style/values/display"
    "${WEBCORE_DIR}/style/values/easing"
    "${WEBCORE_DIR}/style/values/fill-stroke"
    "${WEBCORE_DIR}/style/values/filter-effects"
    "${WEBCORE_DIR}/style/values/flexbox"
    "${WEBCORE_DIR}/style/values/fonts"
    "${WEBCORE_DIR}/style/values/grid"
    "${WEBCORE_DIR}/style/values/images"
    "${WEBCORE_DIR}/style/values/images/kinds"
    "${WEBCORE_DIR}/style/values/inline"
    "${WEBCORE_DIR}/style/values/line-grid"
    "${WEBCORE_DIR}/style/values/link-params"
    "${WEBCORE_DIR}/style/values/lists"
    "${WEBCORE_DIR}/style/values/masking"
    "${WEBCORE_DIR}/style/values/math"
    "${WEBCORE_DIR}/style/values/motion"
    "${WEBCORE_DIR}/style/values/multicol"
    "${WEBCORE_DIR}/style/values/non-standard"
    "${WEBCORE_DIR}/style/values/outline"
    "${WEBCORE_DIR}/style/values/overflow"
    "${WEBCORE_DIR}/style/values/page"
    "${WEBCORE_DIR}/style/values/pointerevents"
    "${WEBCORE_DIR}/style/values/position"
    "${WEBCORE_DIR}/style/values/primitives"
    "${WEBCORE_DIR}/style/values/rhythm"
    "${WEBCORE_DIR}/style/values/scroll-animations"
    "${WEBCORE_DIR}/style/values/scroll-snap"
    "${WEBCORE_DIR}/style/values/scrollbars"
    "${WEBCORE_DIR}/style/values/shapes"
    "${WEBCORE_DIR}/style/values/size-adjust"
    "${WEBCORE_DIR}/style/values/sizing"
    "${WEBCORE_DIR}/style/values/speech"
    "${WEBCORE_DIR}/style/values/svg"
    "${WEBCORE_DIR}/style/values/text"
    "${WEBCORE_DIR}/style/values/text-decoration"
    "${WEBCORE_DIR}/style/values/transforms"
    "${WEBCORE_DIR}/style/values/transforms/functions"
    "${WEBCORE_DIR}/style/values/transitions"
    "${WEBCORE_DIR}/style/values/ui"
    "${WEBCORE_DIR}/style/values/view-transitions"
    "${WEBCORE_DIR}/style/values/viewport"
    "${WEBCORE_DIR}/style/values/will-change"
    "${WEBCORE_DIR}/svg"
    "${WEBCORE_DIR}/svg/animation"
    "${WEBCORE_DIR}/svg/graphics"
    "${WEBCORE_DIR}/svg/graphics/filters"
    "${WEBCORE_DIR}/svg/properties"
    "${WEBCORE_DIR}/testing"
    "${WEBCORE_DIR}/websockets"
    "${WEBCORE_DIR}/workers"
    "${WEBCORE_DIR}/workers/service"
    "${WEBCORE_DIR}/workers/service/background-fetch"
    "${WEBCORE_DIR}/workers/service/context"
    "${WEBCORE_DIR}/workers/service/server"
    "${WEBCORE_DIR}/workers/shared"
    "${WEBCORE_DIR}/workers/shared/context"
    "${WEBCORE_DIR}/worklets"
    "${WEBCORE_DIR}/xml"
    "${WEBCORE_DIR}/xml/parser"
)

set(WebCore_IDL_INCLUDES
    css
    dom
    fileapi
    html
    inspector
    loader
    page
    plugins
    storage
    svg
    workers
    xml

    Modules/WebGPU
    Modules/airplay
    Modules/badge
    Modules/cache
    Modules/compression
    Modules/cookie-store
    Modules/credentialmanagement
    Modules/device-posture
    Modules/encryptedmedia/legacy
    Modules/entriesapi
    Modules/fetch
    Modules/filesystem
    Modules/geolocation
    Modules/highlight
    Modules/identity
    Modules/indexeddb
    Modules/mediacapabilities
    Modules/mediarecorder
    Modules/mediastream
    Modules/model-element
    Modules/notifications
    Modules/paymentrequest
    Modules/permissions
    Modules/push-api
    Modules/reporting
    Modules/speech
    Modules/storage
    Modules/streams
    Modules/web-locks
    Modules/webaudio
    Modules/webdatabase
    Modules/websockets
    Modules/webtransport

    bindings/js

    css/typedom

    css/typedom/color
    css/typedom/numeric
    css/typedom/transform

    html/canvas
    html/closewatcher
    html/shadow
    html/track

    loader/appcache
)

set(WebCore_NON_SVG_IDL_FILES
    Modules/airplay/WebKitPlaybackTargetAvailabilityEvent.idl

    Modules/async-clipboard/Clipboard.idl
    Modules/async-clipboard/ClipboardItem.idl

    Modules/audiosession/DOMAudioSession.idl

    Modules/cache/CacheQueryOptions.idl
    Modules/cache/DOMCache.idl
    Modules/cache/DOMCacheStorage.idl
    Modules/cache/MultiCacheQueryOptions.idl

    Modules/compression/CompressionStream.idl
    Modules/compression/CompressionStreamEncoder.idl
    Modules/compression/DecompressionStream.idl
    Modules/compression/DecompressionStreamDecoder.idl

    Modules/contact-picker/ContactInfo.idl
    Modules/contact-picker/ContactProperty.idl
    Modules/contact-picker/ContactsManager.idl
    Modules/contact-picker/ContactsSelectOptions.idl

    Modules/cookie-store/CookieChangeEvent.idl
    Modules/cookie-store/CookieChangeEventInit.idl
    Modules/cookie-store/CookieInit.idl
    Modules/cookie-store/CookieListItem.idl
    Modules/cookie-store/CookieSameSite.idl
    Modules/cookie-store/CookieStore.idl
    Modules/cookie-store/CookieStoreDeleteOptions.idl
    Modules/cookie-store/CookieStoreGetOptions.idl
    Modules/cookie-store/CookieStoreManager.idl
    Modules/cookie-store/ExtendableCookieChangeEvent.idl
    Modules/cookie-store/ExtendableCookieChangeEventInit.idl

    Modules/credentialmanagement/BasicCredential.idl
    Modules/credentialmanagement/CredentialCreationOptions.idl
    Modules/credentialmanagement/CredentialMediationRequirement.idl
    Modules/credentialmanagement/CredentialRequestOptions.idl
    Modules/credentialmanagement/CredentialsContainer.idl
    Modules/credentialmanagement/FederatedCredentialRequestOptions.idl
    Modules/credentialmanagement/IdentityCredentialRequestOptions.idl
    Modules/credentialmanagement/OTPCredentialRequestOptions.idl

    Modules/device-posture/DevicePosture.idl
    Modules/device-posture/DevicePostureType.idl
    Modules/device-posture/Navigator+DevicePosture.idl

    Modules/documentpip/DocumentPictureInPicture.idl
    Modules/documentpip/DocumentPictureInPictureEvent.idl

    Modules/encryptedmedia/MediaKeyEncryptionScheme.idl
    Modules/encryptedmedia/MediaKeyMessageEvent.idl
    Modules/encryptedmedia/MediaKeyMessageEventInit.idl
    Modules/encryptedmedia/MediaKeyMessageType.idl
    Modules/encryptedmedia/MediaKeySession.idl
    Modules/encryptedmedia/MediaKeySessionType.idl
    Modules/encryptedmedia/MediaKeyStatusMap.idl
    Modules/encryptedmedia/MediaKeySystemAccess.idl
    Modules/encryptedmedia/MediaKeySystemConfiguration.idl
    Modules/encryptedmedia/MediaKeySystemMediaCapability.idl
    Modules/encryptedmedia/MediaKeys.idl
    Modules/encryptedmedia/MediaKeysRequirement.idl

    Modules/entriesapi/DOMFileSystem.idl
    Modules/entriesapi/ErrorCallback.idl
    Modules/entriesapi/FileCallback.idl
    Modules/entriesapi/FileSystemDirectoryEntry.idl
    Modules/entriesapi/FileSystemDirectoryReader.idl
    Modules/entriesapi/FileSystemEntriesCallback.idl
    Modules/entriesapi/FileSystemEntry.idl
    Modules/entriesapi/FileSystemEntryCallback.idl
    Modules/entriesapi/FileSystemFileEntry.idl

    Modules/fetch/DOMWindow+FetchLater.idl
    Modules/fetch/DeferredRequestInit.idl
    Modules/fetch/FetchHeaders.idl
    Modules/fetch/FetchLaterResult.idl
    Modules/fetch/FetchReferrerPolicy.idl
    Modules/fetch/FetchRequest.idl
    Modules/fetch/FetchRequestCache.idl
    Modules/fetch/FetchRequestCredentials.idl
    Modules/fetch/FetchRequestDestination.idl
    Modules/fetch/FetchRequestDuplex.idl
    Modules/fetch/FetchRequestInit.idl
    Modules/fetch/FetchRequestMode.idl
    Modules/fetch/FetchRequestRedirect.idl
    Modules/fetch/FetchResponse.idl
    Modules/fetch/IPAddressSpace.idl
    Modules/fetch/RequestPriority.idl

    Modules/filesystem/FileSystemDirectoryHandle.idl
    Modules/filesystem/FileSystemFileHandle.idl
    Modules/filesystem/FileSystemHandle.idl
    Modules/filesystem/FileSystemSyncAccessHandle.idl
    Modules/filesystem/FileSystemWritableFileStream.idl

    Modules/geolocation/Geolocation.idl
    Modules/geolocation/GeolocationCoordinates.idl
    Modules/geolocation/GeolocationPosition.idl
    Modules/geolocation/GeolocationPositionError.idl
    Modules/geolocation/PositionCallback.idl
    Modules/geolocation/PositionErrorCallback.idl
    Modules/geolocation/PositionOptions.idl

    Modules/highlight/Highlight.idl
    Modules/highlight/HighlightHitResult.idl
    Modules/highlight/HighlightRegistry.idl
    Modules/highlight/HighlightsFromPointOptions.idl

    Modules/identity/DigitalCredential.idl
    Modules/identity/DigitalCredentialGetRequest.idl
    Modules/identity/DigitalCredentialPresentationProtocol.idl
    Modules/identity/DigitalCredentialRequestOptions.idl

    Modules/identity/protocols/ISO18013/MobileDocumentRequest.idl

    Modules/identity/protocols/openid/OpenID4VPMultisignedRequest.idl
    Modules/identity/protocols/openid/OpenID4VPSignature.idl
    Modules/identity/protocols/openid/OpenID4VPSignedRequest.idl

    Modules/indexeddb/IDBCursor.idl
    Modules/indexeddb/IDBCursorDirection.idl
    Modules/indexeddb/IDBCursorWithValue.idl
    Modules/indexeddb/IDBDatabase.idl
    Modules/indexeddb/IDBFactory.idl
    Modules/indexeddb/IDBGetAllOptions.idl
    Modules/indexeddb/IDBIndex.idl
    Modules/indexeddb/IDBKeyRange.idl
    Modules/indexeddb/IDBObjectStore.idl
    Modules/indexeddb/IDBOpenDBRequest.idl
    Modules/indexeddb/IDBRecord.idl
    Modules/indexeddb/IDBRequest.idl
    Modules/indexeddb/IDBTransaction.idl
    Modules/indexeddb/IDBTransactionDurability.idl
    Modules/indexeddb/IDBTransactionMode.idl
    Modules/indexeddb/IDBVersionChangeEvent.idl

    Modules/mediacapabilities/AudioConfiguration.idl
    Modules/mediacapabilities/ColorGamut.idl
    Modules/mediacapabilities/HdrMetadataType.idl
    Modules/mediacapabilities/MediaCapabilities.idl
    Modules/mediacapabilities/MediaCapabilitiesDecodingInfo.idl
    Modules/mediacapabilities/MediaCapabilitiesEncodingInfo.idl
    Modules/mediacapabilities/MediaCapabilitiesInfo.idl
    Modules/mediacapabilities/MediaConfiguration.idl
    Modules/mediacapabilities/MediaDecodingConfiguration.idl
    Modules/mediacapabilities/MediaDecodingType.idl
    Modules/mediacapabilities/MediaEncodingConfiguration.idl
    Modules/mediacapabilities/MediaEncodingType.idl
    Modules/mediacapabilities/TransferFunction.idl
    Modules/mediacapabilities/VideoConfiguration.idl

    Modules/mediacontrols/MediaControlsContextMenuItem.idl
    Modules/mediacontrols/MediaControlsHost.idl
    Modules/mediacontrols/MediaControlsUtils.idl

    Modules/mediarecorder/BlobEvent.idl
    Modules/mediarecorder/MediaRecorder.idl
    Modules/mediarecorder/MediaRecorderErrorEvent.idl

    Modules/mediasession/CallToActionLabel.idl
    Modules/mediasession/MediaImage.idl
    Modules/mediasession/MediaMetadata.idl
    Modules/mediasession/MediaMetadataInit.idl
    Modules/mediasession/MediaPositionState.idl
    Modules/mediasession/MediaSession.idl
    Modules/mediasession/MediaSessionAction.idl
    Modules/mediasession/MediaSessionActionDetails.idl
    Modules/mediasession/MediaSessionActionHandler.idl
    Modules/mediasession/MediaSessionActionHandlerOptions.idl
    Modules/mediasession/MediaSessionCaptionTrack.idl
    Modules/mediasession/MediaSessionCoordinator.idl
    Modules/mediasession/MediaSessionCoordinatorState.idl
    Modules/mediasession/MediaSessionPlaybackState.idl
    Modules/mediasession/MediaSessionReadyState.idl

    Modules/mediasource/BufferedChangeEvent.idl
    Modules/mediasource/ManagedMediaSource.idl
    Modules/mediasource/ManagedSourceBuffer.idl
    Modules/mediasource/MediaSource.idl
    Modules/mediasource/MediaSourceHandle.idl
    Modules/mediasource/MediaSourceInit.idl
    Modules/mediasource/SourceBuffer.idl
    Modules/mediasource/SourceBufferList.idl
    Modules/mediasource/VideoPlaybackQuality.idl

    Modules/mediastream/CanvasCaptureMediaStreamTrack.idl
    Modules/mediastream/DoubleRange.idl
    Modules/mediastream/FillLightMode.idl
    Modules/mediastream/ImageCapture.idl
    Modules/mediastream/InputDeviceInfo.idl
    Modules/mediastream/LongRange.idl
    Modules/mediastream/MediaDeviceInfo.idl
    Modules/mediastream/MediaDevices.idl
    Modules/mediastream/MediaSettingsRange.idl
    Modules/mediastream/MediaStream.idl
    Modules/mediastream/MediaStreamTrack.idl
    Modules/mediastream/MediaStreamTrackEvent.idl
    Modules/mediastream/MediaStreamTrackHandle.idl
    Modules/mediastream/MediaStreamTrackProcessor.idl
    Modules/mediastream/MediaTrackCapabilities.idl
    Modules/mediastream/MediaTrackConstraints.idl
    Modules/mediastream/MediaTrackSupportedConstraints.idl
    Modules/mediastream/MeteringMode.idl
    Modules/mediastream/OverconstrainedError.idl
    Modules/mediastream/OverconstrainedErrorEvent.idl
    Modules/mediastream/PhotoCapabilities.idl
    Modules/mediastream/PhotoSettings.idl
    Modules/mediastream/RTCAnswerOptions.idl
    Modules/mediastream/RTCCertificate.idl
    Modules/mediastream/RTCConfiguration.idl
    Modules/mediastream/RTCDTMFSender.idl
    Modules/mediastream/RTCDTMFToneChangeEvent.idl
    Modules/mediastream/RTCDataChannel.idl
    Modules/mediastream/RTCDataChannelEvent.idl
    Modules/mediastream/RTCDegradationPreference.idl
    Modules/mediastream/RTCDtlsTransport.idl
    Modules/mediastream/RTCDtlsTransportState.idl
    Modules/mediastream/RTCEncodedAudioFrame.idl
    Modules/mediastream/RTCEncodedStreams.idl
    Modules/mediastream/RTCEncodedVideoFrame.idl
    Modules/mediastream/RTCError.idl
    Modules/mediastream/RTCErrorDetailType.idl
    Modules/mediastream/RTCErrorEvent.idl
    Modules/mediastream/RTCIceCandidate.idl
    Modules/mediastream/RTCIceCandidateInit.idl
    Modules/mediastream/RTCIceCandidateType.idl
    Modules/mediastream/RTCIceComponent.idl
    Modules/mediastream/RTCIceConnectionState.idl
    Modules/mediastream/RTCIceGatheringState.idl
    Modules/mediastream/RTCIceProtocol.idl
    Modules/mediastream/RTCIceRole.idl
    Modules/mediastream/RTCIceServer.idl
    Modules/mediastream/RTCIceServerTransportProtocol.idl
    Modules/mediastream/RTCIceTcpCandidateType.idl
    Modules/mediastream/RTCIceTransport.idl
    Modules/mediastream/RTCIceTransportState.idl
    Modules/mediastream/RTCLocalSessionDescriptionInit.idl
    Modules/mediastream/RTCOfferAnswerOptions.idl
    Modules/mediastream/RTCOfferOptions.idl
    Modules/mediastream/RTCPeerConnection.idl
    Modules/mediastream/RTCPeerConnectionIceErrorEvent.idl
    Modules/mediastream/RTCPeerConnectionIceEvent.idl
    Modules/mediastream/RTCPeerConnectionState.idl
    Modules/mediastream/RTCPriorityType.idl
    Modules/mediastream/RTCRtcpParameters.idl
    Modules/mediastream/RTCRtpCapabilities.idl
    Modules/mediastream/RTCRtpCodec.idl
    Modules/mediastream/RTCRtpCodecParameters.idl
    Modules/mediastream/RTCRtpCodingParameters.idl
    Modules/mediastream/RTCRtpContributingSource.idl
    Modules/mediastream/RTCRtpEncodingParameters.idl
    Modules/mediastream/RTCRtpHeaderExtensionParameters.idl
    Modules/mediastream/RTCRtpParameters.idl
    Modules/mediastream/RTCRtpReceiver.idl
    Modules/mediastream/RTCRtpSFrameTransformErrorEvent.idl
    Modules/mediastream/RTCRtpScriptTransform.idl
    Modules/mediastream/RTCRtpScriptTransformer.idl
    Modules/mediastream/RTCRtpSendParameters.idl
    Modules/mediastream/RTCRtpSender.idl
    Modules/mediastream/RTCRtpSynchronizationSource.idl
    Modules/mediastream/RTCRtpTransceiver.idl
    Modules/mediastream/RTCRtpTransceiverDirection.idl
    Modules/mediastream/RTCSctpTransport.idl
    Modules/mediastream/RTCSctpTransportState.idl
    Modules/mediastream/RTCSdpType.idl
    Modules/mediastream/RTCSessionDescription.idl
    Modules/mediastream/RTCSessionDescriptionInit.idl
    Modules/mediastream/RTCSignalingState.idl
    Modules/mediastream/RTCStatsReport.idl
    Modules/mediastream/RTCTrackEvent.idl
    Modules/mediastream/RTCTransformEvent.idl
    Modules/mediastream/RedEyeReduction.idl
    Modules/mediastream/VideoTrackGenerator.idl

    Modules/model-element/HTMLModelElement.idl
    Modules/model-element/HTMLModelElementCamera.idl

    Modules/notifications/Notification.idl
    Modules/notifications/NotificationDirection.idl
    Modules/notifications/NotificationEvent.idl
    Modules/notifications/NotificationOptions.idl
    Modules/notifications/NotificationPermission.idl
    Modules/notifications/NotificationPermissionCallback.idl

    Modules/paymentrequest/AddressErrors.idl
    Modules/paymentrequest/MerchantValidationEvent.idl
    Modules/paymentrequest/PayerErrorFields.idl
    Modules/paymentrequest/PaymentAddress.idl
    Modules/paymentrequest/PaymentComplete.idl
    Modules/paymentrequest/PaymentCompleteDetails.idl
    Modules/paymentrequest/PaymentCurrencyAmount.idl
    Modules/paymentrequest/PaymentDetailsBase.idl
    Modules/paymentrequest/PaymentDetailsInit.idl
    Modules/paymentrequest/PaymentDetailsModifier.idl
    Modules/paymentrequest/PaymentDetailsUpdate.idl
    Modules/paymentrequest/PaymentItem.idl
    Modules/paymentrequest/PaymentMethodChangeEvent.idl
    Modules/paymentrequest/PaymentMethodData.idl
    Modules/paymentrequest/PaymentOptions.idl
    Modules/paymentrequest/PaymentRequest.idl
    Modules/paymentrequest/PaymentRequestUpdateEvent.idl
    Modules/paymentrequest/PaymentRequestUpdateEventInit.idl
    Modules/paymentrequest/PaymentResponse.idl
    Modules/paymentrequest/PaymentShippingOption.idl
    Modules/paymentrequest/PaymentShippingType.idl
    Modules/paymentrequest/PaymentValidationErrors.idl

    Modules/permissions/PermissionDescriptor.idl
    Modules/permissions/PermissionName.idl
    Modules/permissions/PermissionState.idl
    Modules/permissions/PermissionStatus.idl
    Modules/permissions/Permissions.idl

    Modules/phonenumberpossession/PhoneNumberPossessionCredential.idl
    Modules/phonenumberpossession/PhoneNumberPossessionRequestOptions.idl
    Modules/phonenumberpossession/PhoneNumberPossessionResponseType.idl

    Modules/pictureinpicture/PictureInPictureEvent.idl
    Modules/pictureinpicture/PictureInPictureWindow.idl

    Modules/push-api/PushEncryptionKeyName.idl
    Modules/push-api/PushEvent.idl
    Modules/push-api/PushEventInit.idl
    Modules/push-api/PushManager.idl
    Modules/push-api/PushMessageData.idl
    Modules/push-api/PushPermissionState.idl
    Modules/push-api/PushSubscription.idl
    Modules/push-api/PushSubscriptionChangeEvent.idl
    Modules/push-api/PushSubscriptionChangeEventInit.idl
    Modules/push-api/PushSubscriptionJSON.idl
    Modules/push-api/PushSubscriptionOptions.idl
    Modules/push-api/PushSubscriptionOptionsInit.idl

    Modules/remoteplayback/RemotePlayback.idl
    Modules/remoteplayback/RemotePlaybackAvailabilityCallback.idl

    Modules/reporting/Report.idl
    Modules/reporting/ReportingObserver.idl
    Modules/reporting/ReportingObserverCallback.idl

    Modules/screen-wake-lock/WakeLock.idl
    Modules/screen-wake-lock/WakeLockSentinel.idl
    Modules/screen-wake-lock/WakeLockType.idl

    Modules/speech/SpeechRecognitionErrorEvent.idl
    Modules/speech/SpeechRecognition.idl
    Modules/speech/SpeechRecognitionAlternative.idl
    Modules/speech/SpeechRecognitionErrorCode.idl
    Modules/speech/SpeechRecognitionEvent.idl
    Modules/speech/SpeechRecognitionResult.idl
    Modules/speech/SpeechRecognitionResultList.idl
    Modules/speech/SpeechSynthesisErrorEventInit.idl
    Modules/speech/SpeechSynthesis.idl
    Modules/speech/SpeechSynthesisErrorCode.idl
    Modules/speech/SpeechSynthesisErrorEvent.idl
    Modules/speech/SpeechSynthesisEvent.idl
    Modules/speech/SpeechSynthesisEventInit.idl
    Modules/speech/SpeechSynthesisUtterance.idl
    Modules/speech/SpeechSynthesisVoice.idl

    Modules/storage/StorageManager.idl

    Modules/streams/ByteLengthQueuingStrategy.idl
    Modules/streams/CountQueuingStrategy.idl
    Modules/streams/QueuingStrategy.idl
    Modules/streams/QueuingStrategySize.idl
    Modules/streams/ReadableByteStreamController.idl
    Modules/streams/ReadableStreamBYOBReader.idl
    Modules/streams/ReadableStreamBYOBRequest.idl
    Modules/streams/ReadableStream.idl
    Modules/streams/ReadableStreamDefaultController.idl
    Modules/streams/ReadableStreamDefaultReader.idl
    Modules/streams/ReadableStreamReadResult.idl
    Modules/streams/ReadableStreamSource.idl
    Modules/streams/ReadableStreamType.idl
    Modules/streams/StreamPipeOptions.idl
    Modules/streams/TransformStream.idl
    Modules/streams/TransformStreamDefaultController.idl
    Modules/streams/UnderlyingSource.idl
    Modules/streams/UnderlyingSourceCancelCallback.idl
    Modules/streams/UnderlyingSourcePullCallback.idl
    Modules/streams/UnderlyingSourceStartCallback.idl
    Modules/streams/WritableStream.idl
    Modules/streams/WritableStreamDefaultController.idl
    Modules/streams/WritableStreamDefaultWriter.idl
    Modules/streams/WritableStreamSink.idl

    Modules/url-pattern/URLPattern.idl
    Modules/url-pattern/URLPatternInit.idl
    Modules/url-pattern/URLPatternOptions.idl
    Modules/url-pattern/URLPatternResult.idl

    Modules/web-locks/WebLock.idl
    Modules/web-locks/WebLockGrantedCallback.idl
    Modules/web-locks/WebLockManager.idl
    Modules/web-locks/WebLockManagerSnapshot.idl
    Modules/web-locks/WebLockMode.idl

    Modules/webaudio/AnalyserNode.idl
    Modules/webaudio/AnalyserOptions.idl
    Modules/webaudio/AudioBuffer.idl
    Modules/webaudio/AudioBufferOptions.idl
    Modules/webaudio/AudioBufferSourceNode.idl
    Modules/webaudio/AudioBufferSourceOptions.idl
    Modules/webaudio/AudioContext.idl
    Modules/webaudio/AudioContextLatencyCategory.idl
    Modules/webaudio/AudioContextOptions.idl
    Modules/webaudio/AudioContextState.idl
    Modules/webaudio/AudioDestinationNode.idl
    Modules/webaudio/AudioListener.idl
    Modules/webaudio/AudioNode.idl
    Modules/webaudio/AudioNodeOptions.idl
    Modules/webaudio/AudioParam.idl
    Modules/webaudio/AudioParamDescriptor.idl
    Modules/webaudio/AudioParamMap.idl
    Modules/webaudio/AudioProcessingEvent.idl
    Modules/webaudio/AudioProcessingEventInit.idl
    Modules/webaudio/AudioScheduledSourceNode.idl
    Modules/webaudio/AudioSinkInfo.idl
    Modules/webaudio/AudioSinkOptions.idl
    Modules/webaudio/AudioSinkType.idl
    Modules/webaudio/AudioTimestamp.idl
    Modules/webaudio/AudioWorklet.idl
    Modules/webaudio/AudioWorkletGlobalScope.idl
    Modules/webaudio/AudioWorkletNode.idl
    Modules/webaudio/AudioWorkletNodeOptions.idl
    Modules/webaudio/AudioWorkletProcessor.idl
    Modules/webaudio/AudioWorkletProcessorConstructor.idl
    Modules/webaudio/AutomationRate.idl
    Modules/webaudio/BaseAudioContext.idl
    Modules/webaudio/BiquadFilterNode.idl
    Modules/webaudio/BiquadFilterOptions.idl
    Modules/webaudio/BiquadFilterType.idl
    Modules/webaudio/ChannelCountMode.idl
    Modules/webaudio/ChannelInterpretation.idl
    Modules/webaudio/ChannelMergerNode.idl
    Modules/webaudio/ChannelMergerOptions.idl
    Modules/webaudio/ChannelSplitterNode.idl
    Modules/webaudio/ChannelSplitterOptions.idl
    Modules/webaudio/ConstantSourceNode.idl
    Modules/webaudio/ConstantSourceOptions.idl
    Modules/webaudio/ConvolverNode.idl
    Modules/webaudio/ConvolverOptions.idl
    Modules/webaudio/DecodeErrorCallback.idl
    Modules/webaudio/DecodeSuccessCallback.idl
    Modules/webaudio/DelayNode.idl
    Modules/webaudio/DelayOptions.idl
    Modules/webaudio/DistanceModelType.idl
    Modules/webaudio/DynamicsCompressorNode.idl
    Modules/webaudio/DynamicsCompressorOptions.idl
    Modules/webaudio/GainNode.idl
    Modules/webaudio/GainOptions.idl
    Modules/webaudio/IIRFilterNode.idl
    Modules/webaudio/IIRFilterOptions.idl
    Modules/webaudio/MediaElementAudioSourceNode.idl
    Modules/webaudio/MediaElementAudioSourceOptions.idl
    Modules/webaudio/MediaStreamAudioDestinationNode.idl
    Modules/webaudio/MediaStreamAudioSourceNode.idl
    Modules/webaudio/MediaStreamAudioSourceOptions.idl
    Modules/webaudio/OfflineAudioCompletionEvent.idl
    Modules/webaudio/OfflineAudioCompletionEventInit.idl
    Modules/webaudio/OfflineAudioContext.idl
    Modules/webaudio/OfflineAudioContextOptions.idl
    Modules/webaudio/OscillatorNode.idl
    Modules/webaudio/OscillatorOptions.idl
    Modules/webaudio/OscillatorType.idl
    Modules/webaudio/OverSampleType.idl
    Modules/webaudio/PannerNode.idl
    Modules/webaudio/PannerOptions.idl
    Modules/webaudio/PanningModelType.idl
    Modules/webaudio/PeriodicWave.idl
    Modules/webaudio/PeriodicWaveConstraints.idl
    Modules/webaudio/PeriodicWaveOptions.idl
    Modules/webaudio/StereoPannerNode.idl
    Modules/webaudio/StereoPannerOptions.idl
    Modules/webaudio/ScriptProcessorNode.idl
    Modules/webaudio/WaveShaperNode.idl
    Modules/webaudio/WaveShaperOptions.idl

    Modules/webauthn/AllAcceptedCredentialsOptions.idl
    Modules/webauthn/AttestationConveyancePreference.idl
    Modules/webauthn/AuthenticationExtensionsClientInputs.idl
    Modules/webauthn/AuthenticationExtensionsClientInputsJSON.idl
    Modules/webauthn/AuthenticationExtensionsClientOutputs.idl
    Modules/webauthn/AuthenticationExtensionsClientOutputsJSON.idl
    Modules/webauthn/AuthenticationResponseJSON.idl
    Modules/webauthn/AuthenticatorAssertionResponse.idl
    Modules/webauthn/AuthenticatorAttachment.idl
    Modules/webauthn/AuthenticatorAttestationResponse.idl
    Modules/webauthn/AuthenticatorResponse.idl
    Modules/webauthn/AuthenticatorSelectionCriteria.idl
    Modules/webauthn/AuthenticatorTransport.idl
    Modules/webauthn/CredentialPropertiesOutput.idl
    Modules/webauthn/CurrentUserDetailsOptions.idl
    Modules/webauthn/PublicKeyCredential.idl
    Modules/webauthn/PublicKeyCredentialCreationOptions.idl
    Modules/webauthn/PublicKeyCredentialCreationOptionsJSON.idl
    Modules/webauthn/PublicKeyCredentialDescriptor.idl
    Modules/webauthn/PublicKeyCredentialDescriptorJSON.idl
    Modules/webauthn/PublicKeyCredentialEntity.idl
    Modules/webauthn/PublicKeyCredentialParameters.idl
    Modules/webauthn/PublicKeyCredentialRequestOptions.idl
    Modules/webauthn/PublicKeyCredentialRequestOptionsJSON.idl
    Modules/webauthn/PublicKeyCredentialRpEntity.idl
    Modules/webauthn/PublicKeyCredentialType.idl
    Modules/webauthn/PublicKeyCredentialUserEntity.idl
    Modules/webauthn/PublicKeyCredentialUserEntityJSON.idl
    Modules/webauthn/RegistrationResponseJSON.idl
    Modules/webauthn/ResidentKeyRequirement.idl
    Modules/webauthn/UnknownCredentialOptions.idl
    Modules/webauthn/UserVerificationRequirement.idl
    Modules/webauthn/WebAuthnOperationErrorCode.idl
    Modules/webauthn/WebAuthnOperationException.idl

    Modules/webcodecs/AacEncoderConfig.idl
    Modules/webcodecs/AudioSampleFormat.idl
    Modules/webcodecs/AvcEncoderConfig.idl
    Modules/webcodecs/BitrateMode.idl
    Modules/webcodecs/FlacEncoderConfig.idl
    Modules/webcodecs/HardwareAcceleration.idl
    Modules/webcodecs/HevcEncoderConfig.idl
    Modules/webcodecs/LatencyMode.idl
    Modules/webcodecs/OpusEncoderConfig.idl
    Modules/webcodecs/PlaneLayout.idl
    Modules/webcodecs/VideoColorPrimaries.idl
    Modules/webcodecs/VideoColorSpace.idl
    Modules/webcodecs/VideoColorSpaceInit.idl
    Modules/webcodecs/VideoMatrixCoefficients.idl
    Modules/webcodecs/VideoPixelFormat.idl
    Modules/webcodecs/VideoTransferCharacteristics.idl
    Modules/webcodecs/WebCodecsAlphaOption.idl
    Modules/webcodecs/WebCodecsAudioData.idl
    Modules/webcodecs/WebCodecsAudioDataOutputCallback.idl
    Modules/webcodecs/WebCodecsAudioDecoder.idl
    Modules/webcodecs/WebCodecsAudioDecoderConfig.idl
    Modules/webcodecs/WebCodecsAudioDecoderSupport.idl
    Modules/webcodecs/WebCodecsAudioEncoder.idl
    Modules/webcodecs/WebCodecsAudioEncoderConfig.idl
    Modules/webcodecs/WebCodecsAudioEncoderSupport.idl
    Modules/webcodecs/WebCodecsCodecState.idl
    Modules/webcodecs/WebCodecsEncodedAudioChunk.idl
    Modules/webcodecs/WebCodecsEncodedAudioChunkMetadata.idl
    Modules/webcodecs/WebCodecsEncodedAudioChunkOutputCallback.idl
    Modules/webcodecs/WebCodecsEncodedAudioChunkType.idl
    Modules/webcodecs/WebCodecsEncodedVideoChunk.idl
    Modules/webcodecs/WebCodecsEncodedVideoChunkMetadata.idl
    Modules/webcodecs/WebCodecsEncodedVideoChunkOutputCallback.idl
    Modules/webcodecs/WebCodecsEncodedVideoChunkType.idl
    Modules/webcodecs/WebCodecsErrorCallback.idl
    Modules/webcodecs/WebCodecsImageDecodeResult.idl
    Modules/webcodecs/WebCodecsImageDecoder.idl
    Modules/webcodecs/WebCodecsImageTrack.idl
    Modules/webcodecs/WebCodecsImageTrackList.idl
    Modules/webcodecs/WebCodecsSvcOutputMetadata.idl
    Modules/webcodecs/WebCodecsVideoDecoder.idl
    Modules/webcodecs/WebCodecsVideoDecoderConfig.idl
    Modules/webcodecs/WebCodecsVideoDecoderSupport.idl
    Modules/webcodecs/WebCodecsVideoEncoder.idl
    Modules/webcodecs/WebCodecsVideoEncoderConfig.idl
    Modules/webcodecs/WebCodecsVideoEncoderEncodeOptions.idl
    Modules/webcodecs/WebCodecsVideoEncoderSupport.idl
    Modules/webcodecs/WebCodecsVideoFrame.idl
    Modules/webcodecs/WebCodecsVideoFrameOutputCallback.idl

    Modules/webdatabase/Database.idl
    Modules/webdatabase/DatabaseCallback.idl
    Modules/webdatabase/SQLError.idl
    Modules/webdatabase/SQLResultSet.idl
    Modules/webdatabase/SQLResultSetRowList.idl
    Modules/webdatabase/SQLStatementCallback.idl
    Modules/webdatabase/SQLStatementErrorCallback.idl
    Modules/webdatabase/SQLTransaction.idl
    Modules/webdatabase/SQLTransactionCallback.idl
    Modules/webdatabase/SQLTransactionErrorCallback.idl


    Modules/websockets/CloseEvent.idl
    Modules/websockets/WebSocket.idl

    Modules/webtransport/WebTransport.idl
    Modules/webtransport/WebTransportBidirectionalStream.idl
    Modules/webtransport/WebTransportCloseInfo.idl
    Modules/webtransport/WebTransportCongestionControl.idl
    Modules/webtransport/WebTransportConnectionStats.idl
    Modules/webtransport/WebTransportDatagramDuplexStream.idl
    Modules/webtransport/WebTransportDatagramStats.idl
    Modules/webtransport/WebTransportDatagramsWritable.idl
    Modules/webtransport/WebTransportError.idl
    Modules/webtransport/WebTransportErrorOptions.idl
    Modules/webtransport/WebTransportErrorSource.idl
    Modules/webtransport/WebTransportHash.idl
    Modules/webtransport/WebTransportOptions.idl
    Modules/webtransport/WebTransportReceiveStream.idl
    Modules/webtransport/WebTransportReceiveStreamStats.idl
    Modules/webtransport/WebTransportReliabilityMode.idl
    Modules/webtransport/WebTransportSendGroup.idl
    Modules/webtransport/WebTransportSendOptions.idl
    Modules/webtransport/WebTransportSendStream.idl
    Modules/webtransport/WebTransportSendStreamOptions.idl
    Modules/webtransport/WebTransportSendStreamStats.idl
    Modules/webtransport/WebTransportWriter.idl


    animation/AnimationEffect.idl
    animation/AnimationFrameRatePreset.idl
    animation/AnimationPlaybackEvent.idl
    animation/AnimationPlaybackEventInit.idl
    animation/AnimationTimeline.idl
    animation/CSSAnimation.idl
    animation/CSSAnimationEvent.idl
    animation/CSSTransition.idl
    animation/CSSTransitionEvent.idl
    animation/CompositeOperation.idl
    animation/CompositeOperationOrAuto.idl
    animation/ComputedEffectTiming.idl
    animation/CustomAnimationOptions.idl
    animation/CustomEffect.idl
    animation/CustomEffectCallback.idl
    animation/DocumentTimeline.idl
    animation/DocumentTimelineOptions.idl
    animation/EffectTiming.idl
    animation/FillMode.idl
    animation/GetAnimationsOptions.idl
    animation/IterationCompositeOperation.idl
    animation/KeyframeAnimationOptions.idl
    animation/KeyframeEffect.idl
    animation/KeyframeEffectOptions.idl
    animation/OptionalEffectTiming.idl
    animation/PlaybackDirection.idl
    animation/ScrollAxis.idl
    animation/ScrollTimeline.idl
    animation/ScrollTimelineOptions.idl
    animation/TimelineRangeOffset.idl
    animation/ViewTimeline.idl
    animation/ViewTimelineOptions.idl
    animation/WebAnimation.idl

    crypto/CryptoAlgorithmParameters.idl
    crypto/CryptoKey.idl
    crypto/CryptoKeyPair.idl
    crypto/CryptoKeyUsage.idl
    crypto/JsonWebKey.idl
    crypto/RsaOtherPrimesInfo.idl
    crypto/SubtleCrypto.idl

    crypto/keys/CryptoAesKeyAlgorithm.idl
    crypto/keys/CryptoEcKeyAlgorithm.idl
    crypto/keys/CryptoHmacKeyAlgorithm.idl
    crypto/keys/CryptoKeyAlgorithm.idl
    crypto/keys/CryptoRsaHashedKeyAlgorithm.idl
    crypto/keys/CryptoRsaKeyAlgorithm.idl

    crypto/parameters/AesCbcCfbParams.idl
    crypto/parameters/AesCtrParams.idl
    crypto/parameters/AesGcmParams.idl
    crypto/parameters/AesKeyParams.idl
    crypto/parameters/EcKeyParams.idl
    crypto/parameters/EcdhKeyDeriveParams.idl
    crypto/parameters/EcdsaParams.idl
    crypto/parameters/HkdfParams.idl
    crypto/parameters/HmacKeyParams.idl
    crypto/parameters/Pbkdf2Params.idl
    crypto/parameters/RsaHashedImportParams.idl
    crypto/parameters/RsaHashedKeyGenParams.idl
    crypto/parameters/RsaKeyGenParams.idl
    crypto/parameters/RsaOaepParams.idl
    crypto/parameters/RsaPssParams.idl
    crypto/parameters/X25519Params.idl

    css/CSSConditionRule.idl
    css/CSSContainerRule.idl
    css/CSSCounterStyleRule.idl
    css/CSSEnvironmentMapRule.idl
    css/CSSFontFaceDescriptors.idl
    css/CSSFontFaceRule.idl
    css/CSSFontFeatureValuesRule.idl
    css/CSSFontPaletteValuesRule.idl
    css/CSSFunctionDeclarations.idl
    css/CSSFunctionDescriptors.idl
    css/CSSFunctionRule.idl
    css/CSSGroupingRule.idl
    css/CSSImportRule.idl
    css/CSSKeyframeRule.idl
    css/CSSKeyframesRule.idl
    css/CSSLayerBlockRule.idl
    css/CSSLayerStatementRule.idl
    css/CSSMediaRule.idl
    css/CSSNamespaceRule.idl
    css/CSSNestedDeclarations.idl
    css/CSSPageDescriptors.idl
    css/CSSPageRule.idl
    css/CSSPaintCallback.idl
    css/CSSPaintSize.idl
    css/CSSPositionTryDescriptors.idl
    css/CSSPositionTryRule.idl
    css/CSSPropertyRule.idl
    css/CSSRule.idl
    css/CSSRuleList.idl
    css/CSSScopeRule.idl
    css/CSSStartingStyleRule.idl
    css/CSSStyleDeclaration.idl
    css/CSSStyleProperties.idl
    css/CSSStyleRule.idl
    css/CSSStyleSheet.idl
    css/CSSSupportsRule.idl
    css/CSSViewTransitionRule.idl
    css/DOMCSSCustomPropertyDescriptor.idl
    css/DOMCSSNamespace.idl
    css/DOMMatrix.idl
    css/DOMMatrix2DInit.idl
    css/DOMMatrixInit.idl
    css/DOMMatrixReadOnly.idl
    css/FontFace.idl
    css/FontFaceLoadStatus.idl
    css/FontFaceSet.idl
    css/MediaList.idl
    css/MediaQueryList.idl
    css/MediaQueryListEvent.idl
    css/StyleMedia.idl
    css/StyleSheet.idl
    css/StyleSheetList.idl

    css/deprecated-cssom/DeprecatedCSSOMCounter.idl
    css/deprecated-cssom/DeprecatedCSSOMPrimitiveValue.idl
    css/deprecated-cssom/DeprecatedCSSOMRGBColor.idl
    css/deprecated-cssom/DeprecatedCSSOMRect.idl
    css/deprecated-cssom/DeprecatedCSSOMValue.idl
    css/deprecated-cssom/DeprecatedCSSOMValueList.idl

    css/typedom/CSSNumericValue.idl
    css/typedom/CSSOMKeywordValue.idl
    css/typedom/CSSOMVariableReferenceValue.idl
    css/typedom/CSSStyleImageValue.idl
    css/typedom/CSSStyleValue.idl
    css/typedom/CSSUnitValue.idl
    css/typedom/CSSUnparsedValue.idl
    css/typedom/StylePropertyMap.idl
    css/typedom/StylePropertyMapReadOnly.idl

    css/typedom/color/CSSHSL.idl
    css/typedom/color/CSSHWB.idl
    css/typedom/color/CSSLCH.idl
    css/typedom/color/CSSLab.idl
    css/typedom/color/CSSOKLCH.idl
    css/typedom/color/CSSOKLab.idl
    css/typedom/color/CSSOMColor.idl
    css/typedom/color/CSSOMColorValue.idl
    css/typedom/color/CSSRGB.idl

    css/typedom/numeric/CSSMathClamp.idl
    css/typedom/numeric/CSSMathInvert.idl
    css/typedom/numeric/CSSMathMax.idl
    css/typedom/numeric/CSSMathMin.idl
    css/typedom/numeric/CSSMathNegate.idl
    css/typedom/numeric/CSSMathOperator.idl
    css/typedom/numeric/CSSMathProduct.idl
    css/typedom/numeric/CSSMathSum.idl
    css/typedom/numeric/CSSMathValue.idl
    css/typedom/numeric/CSSNumericArray.idl
    css/typedom/numeric/CSSNumericBaseType.idl
    css/typedom/numeric/CSSNumericType.idl

    css/typedom/transform/CSSMatrixComponent.idl
    css/typedom/transform/CSSMatrixComponentOptions.idl
    css/typedom/transform/CSSPerspective.idl
    css/typedom/transform/CSSRotate.idl
    css/typedom/transform/CSSScale.idl
    css/typedom/transform/CSSSkew.idl
    css/typedom/transform/CSSSkewX.idl
    css/typedom/transform/CSSSkewY.idl
    css/typedom/transform/CSSTransformComponent.idl
    css/typedom/transform/CSSTransformValue.idl
    css/typedom/transform/CSSTranslate.idl

    dom/AbortAlgorithm.idl
    dom/AbortController.idl
    dom/AbortSignal.idl
    dom/AbstractRange.idl
    dom/AddEventListenerOptions.idl
    dom/AriaNotifyOptions.idl
    dom/Attr.idl
    dom/BeforeUnloadEvent.idl
    dom/BroadcastChannel.idl
    dom/CDATASection.idl
    dom/CaretPosition.idl
    dom/CaretPositionFromPointOptions.idl
    dom/CharacterData.idl
    dom/CheckVisibilityOptions.idl
    dom/ClipboardEvent.idl
    dom/CommandEvent.idl
    dom/Comment.idl
    dom/CompositionEvent.idl
    dom/ContentVisibilityAutoStateChangeEvent.idl
    dom/CreateHTMLCallback.idl
    dom/CreateScriptCallback.idl
    dom/CreateScriptURLCallback.idl
    dom/CustomElementRegistry.idl
    dom/CustomEvent.idl
    dom/CustomStateSet.idl
    dom/DOMException.idl
    dom/DOMImplementation.idl
    dom/DOMPoint.idl
    dom/DOMPointInit.idl
    dom/DOMPointReadOnly.idl
    dom/DOMQuad.idl
    dom/DOMQuadInit.idl
    dom/DOMRect.idl
    dom/DOMRectInit.idl
    dom/DOMRectList.idl
    dom/DOMRectReadOnly.idl
    dom/DOMStringList.idl
    dom/DOMStringMap.idl
    dom/DataTransfer.idl
    dom/DataTransferItem.idl
    dom/DataTransferItemList.idl
    dom/DeviceMotionEvent.idl
    dom/DeviceOrientationEvent.idl
    dom/DeviceOrientationOrMotionPermissionState.idl
    dom/Document.idl
    dom/DocumentFragment.idl
    dom/DocumentType.idl
    dom/DragEvent.idl
    dom/Element.idl
    dom/ElementCreationOptions.idl
    dom/ElementInternals.idl
    dom/ErrorEvent.idl
    dom/Event.idl
    dom/EventInit.idl
    dom/EventListenerOptions.idl
    dom/EventModifierInit.idl
    dom/EventTarget.idl
    dom/FocusEvent.idl
    dom/FocusOptions.idl
    dom/FormDataEvent.idl
    dom/FullscreenOptions.idl
    dom/GetHTMLOptions.idl
    dom/HashChangeEvent.idl
    dom/IdleDeadline.idl
    dom/IdleRequestCallback.idl
    dom/IdleRequestOptions.idl
    dom/ImportNodeOptions.idl
    dom/InputEvent.idl
    dom/KeyboardEvent.idl
    dom/MapperCallback.idl
    dom/MessageChannel.idl
    dom/MessageEvent.idl
    dom/MessagePort.idl
    dom/MouseEvent.idl
    dom/MouseEventInit.idl
    dom/MutationCallback.idl
    dom/MutationEvent.idl
    dom/MutationObserver.idl
    dom/MutationRecord.idl
    dom/NamedNodeMap.idl
    dom/Node.idl
    dom/NodeFilter.idl
    dom/NodeIterator.idl
    dom/NodeList.idl
    dom/Observable.idl
    dom/ObservableInspector.idl
    dom/ObservableInspectorAbortCallback.idl
    dom/PageRevealEvent.idl
    dom/PageSwapEvent.idl
    dom/PageTransitionEvent.idl
    dom/PointerEvent.idl
    dom/PointerLockOptions.idl
    dom/PopStateEvent.idl
    dom/PredicateCallback.idl
    dom/ProcessingInstruction.idl
    dom/ProgressEvent.idl
    dom/PromiseRejectionEvent.idl
    dom/QuotaExceededError.idl
    dom/QuotaExceededErrorOptions.idl
    dom/Range.idl
    dom/ReducerCallback.idl
    dom/RequestAnimationFrameCallback.idl
    dom/Scheduler.idl
    dom/SchedulerPostTaskCallback.idl
    dom/SchedulerPostTaskOptions.idl
    dom/SecurityPolicyViolationEvent.idl
    dom/SecurityPolicyViolationEventDisposition.idl
    dom/ShadowRoot.idl
    dom/ShadowRootInit.idl
    dom/ShadowRootMode.idl
    dom/SlotAssignmentMode.idl
    dom/StartViewTransitionOptions.idl
    dom/StaticRange.idl
    dom/StringCallback.idl
    dom/SubscribeOptions.idl
    dom/Subscriber.idl
    dom/SubscriberCallback.idl
    dom/SubscriptionObserver.idl
    dom/SubscriptionObserverCallback.idl
    dom/TaskPriority.idl
    dom/Text.idl
    dom/TextDecoder.idl
    dom/TextDecoderStream.idl
    dom/TextDecoderStreamDecoder.idl
    dom/TextEncoder.idl
    dom/TextEncoderStream.idl
    dom/TextEncoderStreamEncoder.idl
    dom/TextEvent.idl
    dom/ToggleEvent.idl
    dom/Touch.idl
    dom/TouchEvent.idl
    dom/TouchList.idl
    dom/TreeWalker.idl
    dom/TrustedHTML.idl
    dom/TrustedScript.idl
    dom/TrustedScriptURL.idl
    dom/TrustedTypePolicy.idl
    dom/TrustedTypePolicyFactory.idl
    dom/TrustedTypePolicyOptions.idl
    dom/UIEvent.idl
    dom/UIEventInit.idl
    dom/ValidityStateFlags.idl
    dom/ViewTransition.idl
    dom/ViewTransitionTypeSet.idl
    dom/ViewTransitionUpdateCallback.idl
    dom/VisibilityState.idl
    dom/VisitorCallback.idl
    dom/WheelEvent.idl
    dom/XMLDocument.idl

    fileapi/Blob.idl
    fileapi/BlobCallback.idl
    fileapi/BlobPropertyBag.idl
    fileapi/EndingType.idl
    fileapi/File.idl
    fileapi/FileList.idl
    fileapi/FileReader.idl
    fileapi/FileReaderSync.idl

    html/CaptionDisplaySettingsOptions.idl
    html/DOMFormData.idl
    html/DOMTokenList.idl
    html/DOMURL.idl
    html/HTMLAllCollection.idl
    html/HTMLAnchorElement.idl
    html/HTMLAreaElement.idl
    html/HTMLAttachmentElement.idl
    html/HTMLAudioElement.idl
    html/HTMLBRElement.idl
    html/HTMLBaseElement.idl
    html/HTMLBodyElement.idl
    html/HTMLButtonElement.idl
    html/HTMLCanvasElement.idl
    html/HTMLCollection.idl
    html/HTMLDListElement.idl
    html/HTMLDataElement.idl
    html/HTMLDataListElement.idl
    html/HTMLDetailsElement.idl
    html/HTMLDialogElement.idl
    html/HTMLDirectoryElement.idl
    html/HTMLDivElement.idl
    html/HTMLDocument.idl
    html/HTMLElement.idl
    html/HTMLEmbedElement.idl
    html/HTMLFieldSetElement.idl
    html/HTMLFontElement.idl
    html/HTMLFormControlsCollection.idl
    html/HTMLFormElement.idl
    html/HTMLFrameElement.idl
    html/HTMLFrameSetElement.idl
    html/HTMLHRElement.idl
    html/HTMLHeadElement.idl
    html/HTMLHeadingElement.idl
    html/HTMLHtmlElement.idl
    html/HTMLIFrameElement.idl
    html/HTMLImageElement.idl
    html/HTMLInputElement.idl
    html/HTMLLIElement.idl
    html/HTMLLabelElement.idl
    html/HTMLLegendElement.idl
    html/HTMLLinkElement.idl
    html/HTMLMapElement.idl
    html/HTMLMarqueeElement.idl
    html/HTMLMediaElement.idl
    html/HTMLMenuElement.idl
    html/HTMLMetaElement.idl
    html/HTMLMeterElement.idl
    html/HTMLModElement.idl
    html/HTMLOListElement.idl
    html/HTMLObjectElement.idl
    html/HTMLOptGroupElement.idl
    html/HTMLOptionElement.idl
    html/HTMLOptionsCollection.idl
    html/HTMLOutputElement.idl
    html/HTMLParagraphElement.idl
    html/HTMLParamElement.idl
    html/HTMLPictureElement.idl
    html/HTMLPreElement.idl
    html/HTMLProgressElement.idl
    html/HTMLQuoteElement.idl
    html/HTMLScriptElement.idl
    html/HTMLSelectElement.idl
    html/HTMLSelectedContentElement.idl
    html/HTMLSlotElement.idl
    html/HTMLSourceElement.idl
    html/HTMLSpanElement.idl
    html/HTMLStyleElement.idl
    html/HTMLTableCaptionElement.idl
    html/HTMLTableCellElement.idl
    html/HTMLTableColElement.idl
    html/HTMLTableElement.idl
    html/HTMLTableRowElement.idl
    html/HTMLTableSectionElement.idl
    html/HTMLTemplateElement.idl
    html/HTMLTextAreaElement.idl
    html/HTMLTimeElement.idl
    html/HTMLTitleElement.idl
    html/HTMLTrackElement.idl
    html/HTMLUListElement.idl
    html/HTMLUnknownElement.idl
    html/HTMLVideoElement.idl
    html/ImageBitmap.idl
    html/ImageBitmapOptions.idl
    html/ImageData.idl
    html/ImageDataPixelFormat.idl
    html/ImageDataSettings.idl
    html/MediaController.idl
    html/MediaEncryptedEvent.idl
    html/MediaError.idl
    html/OffscreenCanvas.idl
    html/Origin.idl
    html/RadioNodeList.idl
    html/ResolvedCaptionDisplaySettingsOptions.idl
    html/SubmitEvent.idl
    html/TextMetrics.idl
    html/TimeRanges.idl
    html/URLSearchParams.idl
    html/UserActivation.idl
    html/ValidityState.idl
    html/VideoFrameMetadata.idl
    html/VideoFrameRequestCallback.idl
    html/VoidCallback.idl

    html/canvas/CanvasDirection.idl
    html/canvas/CanvasElementImage.idl
    html/canvas/CanvasFillRule.idl
    html/canvas/CanvasFontKerning.idl
    html/canvas/CanvasFontStretch.idl
    html/canvas/CanvasFontVariantCaps.idl
    html/canvas/CanvasGradient.idl
    html/canvas/CanvasLineCap.idl
    html/canvas/CanvasLineJoin.idl
    html/canvas/CanvasPaintEvent.idl
    html/canvas/CanvasPattern.idl
    html/canvas/CanvasRenderingContext2D.idl
    html/canvas/CanvasRenderingContext2DSettings.idl
    html/canvas/CanvasTextAlign.idl
    html/canvas/CanvasTextBaseline.idl
    html/canvas/CanvasToneMapping.idl
    html/canvas/CanvasToneMappingMode.idl
    html/canvas/ImageBitmapRenderingContext.idl
    html/canvas/ImageBitmapRenderingContextSettings.idl
    html/canvas/ImageSmoothingQuality.idl
    html/canvas/OffscreenCanvasRenderingContext2D.idl
    html/canvas/PaintRenderingContext2D.idl
    html/canvas/Path2D.idl
    html/canvas/PredefinedColorSpace.idl
    html/canvas/RenderingMode.idl
    html/canvas/UpdateElementGeometryOptions.idl

    html/closewatcher/CloseWatcher.idl

    html/track/AudioTrack.idl
    html/track/AudioTrackConfiguration.idl
    html/track/AudioTrackList.idl
    html/track/DataCue.idl
    html/track/TextTrack.idl
    html/track/TextTrackCue.idl
    html/track/TextTrackCueGeneric.idl
    html/track/TextTrackCueList.idl
    html/track/TextTrackList.idl
    html/track/TrackEvent.idl
    html/track/VTTCue.idl
    html/track/VTTRegion.idl
    html/track/VTTRegionList.idl
    html/track/VideoTrack.idl
    html/track/VideoTrackConfiguration.idl
    html/track/VideoTrackList.idl

    inspector/CommandLineAPIHost.idl
    inspector/InspectorAuditAccessibilityObject.idl
    inspector/InspectorAuditDOMObject.idl
    inspector/InspectorAuditResourcesObject.idl
    inspector/InspectorFrontendHost.idl
    inspector/RTCLogsCallback.idl


    mathml/MathMLAnchorElement.idl
    mathml/MathMLElement.idl
    mathml/MathMLMathElement.idl

    page/BarProp.idl
    page/Crypto.idl
    page/DOMSelection.idl
    page/DOMWindow.idl
    page/EventCounts.idl
    page/EventSource.idl
    page/FragmentDirective.idl
    page/GetComposedRangesOptions.idl
    page/History.idl
    page/IsLoggedIn.idl
    page/IntersectionObserver.idl
    page/IntersectionObserverCallback.idl
    page/IntersectionObserverEntry.idl
    page/LargestContentfulPaint.idl
    page/Location.idl
    page/NavigateEvent.idl
    page/Navigation.idl
    page/NavigationActivation.idl
    page/NavigationCurrentEntryChangeEvent.idl
    page/NavigationDestination.idl
    page/NavigationHistoryBehavior.idl
    page/NavigationHistoryEntry.idl
    page/NavigationInterceptHandler.idl
    page/NavigationNavigateOptions.idl
    page/NavigationNavigationType.idl
    page/NavigationOptions.idl
    page/NavigationPrecommitController.idl
    page/NavigationPrecommitHandler.idl
    page/NavigationReloadOptions.idl
    page/NavigationTransition.idl
    page/Navigator.idl
    page/NavigatorUABrandVersion.idl
    page/NavigatorUAData.idl
    page/Performance.idl
    page/PerformanceEntry.idl
    page/PerformanceEventTiming.idl
    page/PerformanceMark.idl
    page/PerformanceMarkOptions.idl
    page/PerformanceMeasure.idl
    page/PerformanceMeasureOptions.idl
    page/PerformanceObserver.idl
    page/PerformanceObserverCallback.idl
    page/PerformanceObserverEntryList.idl
    page/PerformanceNavigation.idl
    page/PerformanceNavigationTiming.idl
    page/PerformancePaintTiming.idl
    page/PerformanceResourceTiming.idl
    page/PerformanceServerTiming.idl
    page/PerformanceTiming.idl
    page/ResizeObserver.idl
    page/ResizeObserverBoxOptions.idl
    page/ResizeObserverCallback.idl
    page/ResizeObserverEntry.idl
    page/ResizeObserverOptions.idl
    page/ResizeObserverSize.idl
    page/Screen.idl
    page/ScreenOrientation.idl
    page/ScrollBehavior.idl
    page/ScrollIntoViewContainer.idl
    page/ScrollIntoViewOptions.idl
    page/ScrollLogicalPosition.idl
    page/ScrollOptions.idl
    page/ScrollToOptions.idl
    page/ShareData.idl
    page/StructuredSerializeOptions.idl
    page/UADataValues.idl
    page/UALowEntropyJSON.idl
    page/UndoItem.idl
    page/UndoManager.idl
    page/Viewport.idl
    page/VisualViewport.idl
    page/WebKitBuffer.idl
    page/WebKitBufferNamespace.idl
    page/WebKitJSHandle.idl
    page/WebKitNodeSnapshot.idl
    page/WebKitPoint.idl
    page/WindowPostMessageOptions.idl
    page/WorkerNavigator.idl


    plugins/DOMMimeType.idl
    plugins/DOMMimeTypeArray.idl
    plugins/DOMPlugin.idl
    plugins/DOMPluginArray.idl

    storage/Storage.idl
    storage/StorageEvent.idl

    workers/DedicatedWorkerGlobalScope.idl
    workers/Worker.idl
    workers/WorkerGlobalScope.idl
    workers/WorkerLocation.idl
    workers/WorkerOptions.idl
    workers/WorkerType.idl

    workers/service/ExtendableEvent.idl
    workers/service/ExtendableEventInit.idl
    workers/service/ExtendableMessageEvent.idl
    workers/service/FetchEvent.idl
    workers/service/InstallEvent.idl
    workers/service/RouterCondition.idl
    workers/service/RouterRule.idl
    workers/service/RouterSourceDict.idl
    workers/service/RouterSourceEnum.idl
    workers/service/RunningStatus.idl
    workers/service/NavigationPreloadManager.idl
    workers/service/NavigationPreloadState.idl
    workers/service/ServiceWorker.idl
    workers/service/ServiceWorkerClient.idl
    workers/service/ServiceWorkerClientType.idl
    workers/service/ServiceWorkerClients.idl
    workers/service/ServiceWorkerContainer.idl
    workers/service/ServiceWorkerGlobalScope.idl
    workers/service/ServiceWorkerRegistration.idl
    workers/service/ServiceWorkerUpdateViaCache.idl
    workers/service/ServiceWorkerWindowClient.idl

    workers/service/background-fetch/BackgroundFetchEvent.idl
    workers/service/background-fetch/BackgroundFetchEventInit.idl
    workers/service/background-fetch/BackgroundFetchFailureReason.idl
    workers/service/background-fetch/BackgroundFetchManager.idl
    workers/service/background-fetch/BackgroundFetchOptions.idl
    workers/service/background-fetch/BackgroundFetchRecord.idl
    workers/service/background-fetch/BackgroundFetchRegistration.idl
    workers/service/background-fetch/BackgroundFetchResult.idl
    workers/service/background-fetch/BackgroundFetchUIOptions.idl
    workers/service/background-fetch/BackgroundFetchUpdateUIEvent.idl
    workers/service/background-fetch/ImageResource.idl

    workers/shared/SharedWorker.idl
    workers/shared/SharedWorkerGlobalScope.idl

    worklets/PaintWorkletGlobalScope.idl
    worklets/Worklet.idl
    worklets/WorkletGlobalScope.idl
    worklets/WorkletOptions.idl

    xml/CustomXPathNSResolver.idl
    xml/DOMParser.idl
    xml/XMLHttpRequest.idl
    xml/XMLHttpRequestEventTarget.idl
    xml/XMLHttpRequestProgressEvent.idl
    xml/XMLHttpRequestUpload.idl
    xml/XMLSerializer.idl
    xml/XPathEvaluator.idl
    xml/XPathExpression.idl
    xml/XPathNSResolver.idl
    xml/XPathResult.idl
    xml/XSLTProcessor.idl
)

set(WebCore_SVG_IDL_FILES
    svg/SVGAElement.idl
    svg/SVGAngle.idl
    svg/SVGAnimateElement.idl
    svg/SVGAnimateMotionElement.idl
    svg/SVGAnimateTransformElement.idl
    svg/SVGAnimatedAngle.idl
    svg/SVGAnimatedBoolean.idl
    svg/SVGAnimatedEnumeration.idl
    svg/SVGAnimatedInteger.idl
    svg/SVGAnimatedLength.idl
    svg/SVGAnimatedLengthList.idl
    svg/SVGAnimatedNumber.idl
    svg/SVGAnimatedNumberList.idl
    svg/SVGAnimatedPreserveAspectRatio.idl
    svg/SVGAnimatedRect.idl
    svg/SVGAnimatedString.idl
    svg/SVGAnimatedTransformList.idl
    svg/SVGAnimationElement.idl
    svg/SVGCircleElement.idl
    svg/SVGClipPathElement.idl
    svg/SVGComponentTransferFunctionElement.idl
    svg/SVGDefsElement.idl
    svg/SVGDescElement.idl
    svg/SVGElement.idl
    svg/SVGEllipseElement.idl
    svg/SVGFEBlendElement.idl
    svg/SVGFEColorMatrixElement.idl
    svg/SVGFEComponentTransferElement.idl
    svg/SVGFECompositeElement.idl
    svg/SVGFEConvolveMatrixElement.idl
    svg/SVGFEDiffuseLightingElement.idl
    svg/SVGFEDisplacementMapElement.idl
    svg/SVGFEDistantLightElement.idl
    svg/SVGFEDropShadowElement.idl
    svg/SVGFEFloodElement.idl
    svg/SVGFEFuncAElement.idl
    svg/SVGFEFuncBElement.idl
    svg/SVGFEFuncGElement.idl
    svg/SVGFEFuncRElement.idl
    svg/SVGFEGaussianBlurElement.idl
    svg/SVGFEImageElement.idl
    svg/SVGFEMergeElement.idl
    svg/SVGFEMergeNodeElement.idl
    svg/SVGFEMorphologyElement.idl
    svg/SVGFEOffsetElement.idl
    svg/SVGFEPointLightElement.idl
    svg/SVGFESpecularLightingElement.idl
    svg/SVGFESpotLightElement.idl
    svg/SVGFETileElement.idl
    svg/SVGFETurbulenceElement.idl
    svg/SVGFilterElement.idl
    svg/SVGForeignObjectElement.idl
    svg/SVGGElement.idl
    svg/SVGGeometryElement.idl
    svg/SVGGradientElement.idl
    svg/SVGGraphicsElement.idl
    svg/SVGImageElement.idl
    svg/SVGLength.idl
    svg/SVGLengthList.idl
    svg/SVGLineElement.idl
    svg/SVGLinearGradientElement.idl
    svg/SVGMPathElement.idl
    svg/SVGMarkerElement.idl
    svg/SVGMaskElement.idl
    svg/SVGMatrix.idl
    svg/SVGMetadataElement.idl
    svg/SVGNumber.idl
    svg/SVGNumberList.idl
    svg/SVGPathElement.idl
    svg/SVGPatternElement.idl
    svg/SVGPoint.idl
    svg/SVGPointList.idl
    svg/SVGPolygonElement.idl
    svg/SVGPolylineElement.idl
    svg/SVGPreserveAspectRatio.idl
    svg/SVGRadialGradientElement.idl
    svg/SVGRect.idl
    svg/SVGRectElement.idl
    svg/SVGSVGElement.idl
    svg/SVGScriptElement.idl
    svg/SVGSetElement.idl
    svg/SVGStopElement.idl
    svg/SVGStringList.idl
    svg/SVGStyleElement.idl
    svg/SVGSwitchElement.idl
    svg/SVGSymbolElement.idl
    svg/SVGTSpanElement.idl
    svg/SVGTextContentElement.idl
    svg/SVGTextElement.idl
    svg/SVGTextPathElement.idl
    svg/SVGTextPositioningElement.idl
    svg/SVGTitleElement.idl
    svg/SVGTransform.idl
    svg/SVGTransformList.idl
    svg/SVGUnitTypes.idl
    svg/SVGUseElement.idl
    svg/SVGViewElement.idl
    svg/SVGViewSpec.idl
)

list(APPEND WebCore_PRIVATE_INCLUDE_DIRECTORIES
    "${WEBCORE_DIR}/Modules/gamepad"
)

list(APPEND WebCore_IDL_INCLUDES
    Modules/gamepad
)

list(APPEND WebCore_NON_SVG_IDL_FILES
    Modules/gamepad/Gamepad.idl
    Modules/gamepad/GamepadButton.idl
    Modules/gamepad/GamepadEffectParameters.idl
    Modules/gamepad/GamepadEvent.idl
    Modules/gamepad/GamepadHapticActuator.idl
    Modules/gamepad/GamepadHapticEffectType.idl
)

if (ENABLE_GAMEPAD)
    list(APPEND WebCore_SOURCES
        Modules/gamepad/Gamepad.cpp
        Modules/gamepad/GamepadButton.cpp
        Modules/gamepad/GamepadEvent.cpp
        Modules/gamepad/GamepadHapticActuator.cpp
        Modules/gamepad/GamepadManager.cpp
        Modules/gamepad/NavigatorGamepad.cpp

        platform/gamepad/EmptyGamepadProvider.cpp
        platform/gamepad/GamepadProvider.cpp
    )
endif ()

list(APPEND WebCore_NON_SVG_IDL_FILES
    Modules/webxr/WebXRAnchor.idl
    Modules/webxr/WebXRAnchorSet.idl
    Modules/webxr/WebXRBoundedReferenceSpace.idl
    Modules/webxr/WebXRFrame+Anchors.idl
    Modules/webxr/WebXRFrame.idl
    Modules/webxr/WebXRHand.idl
    Modules/webxr/WebXRHitTestResult+Anchors.idl
    Modules/webxr/WebXRHitTestResult.idl
    Modules/webxr/WebXRHitTestSource.idl
    Modules/webxr/WebXRInputSource.idl
    Modules/webxr/WebXRInputSourceArray.idl
    Modules/webxr/WebXRJointPose.idl
    Modules/webxr/WebXRJointSpace.idl
    Modules/webxr/WebXRLayer.idl
    Modules/webxr/WebXRPlane.idl
    Modules/webxr/WebXRPlaneSet.idl
    Modules/webxr/WebXRPose.idl
    Modules/webxr/WebXRRay.idl
    Modules/webxr/WebXRReferenceSpace.idl
    Modules/webxr/WebXRRenderState.idl
    Modules/webxr/WebXRRigidTransform.idl
    Modules/webxr/WebXRSession.idl
    Modules/webxr/WebXRSpace.idl
    Modules/webxr/WebXRSystem.idl
    Modules/webxr/WebXRTransientInputHitTestResult.idl
    Modules/webxr/WebXRTransientInputHitTestSource.idl
    Modules/webxr/WebXRView.idl
    Modules/webxr/WebXRViewerPose.idl
    Modules/webxr/WebXRViewport.idl
    Modules/webxr/WebXRWebGLLayer.idl
    Modules/webxr/XRCompositionLayer.idl
    Modules/webxr/XRPlaneOrientation.idl
    Modules/webxr/XRCubeLayer.idl
    Modules/webxr/XRCubeLayerInit.idl
    Modules/webxr/XRCylinderLayer.idl
    Modules/webxr/XRCylinderLayerInit.idl
    Modules/webxr/XREquirectLayer.idl
    Modules/webxr/XREquirectLayerInit.idl
    Modules/webxr/XREnvironmentBlendMode.idl
    Modules/webxr/XREye.idl
    Modules/webxr/XRFrameRequestCallback.idl
    Modules/webxr/XRGPUBinding.idl
    Modules/webxr/XRGPULayerInit.idl
    Modules/webxr/XRGPUProjectionLayerInit.idl
    Modules/webxr/XRGPUSubImage.idl
    Modules/webxr/XRHandJoint.idl
    Modules/webxr/XRHandedness.idl
    Modules/webxr/XRHitTestOptionsInit.idl
    Modules/webxr/XRHitTestTrackableType.idl
    Modules/webxr/XRInputSourceEvent.idl
    Modules/webxr/XRInputSourcesChangeEvent.idl
    Modules/webxr/XRInteractionMode.idl
    Modules/webxr/XRLayerEvent.idl
    Modules/webxr/XRLayerInit.idl
    Modules/webxr/XRLayerLayout.idl
    Modules/webxr/XRLayerQuality.idl
    Modules/webxr/XRProjectionLayer.idl
    Modules/webxr/XRProjectionLayerInit.idl
    Modules/webxr/XRQuadLayer.idl
    Modules/webxr/XRQuadLayerInit.idl
    Modules/webxr/XRRayDirectionInit.idl
    Modules/webxr/XRReferenceSpaceEvent.idl
    Modules/webxr/XRReferenceSpaceType.idl
    Modules/webxr/XRRenderStateInit.idl
    Modules/webxr/XRSessionEvent.idl
    Modules/webxr/XRSessionInit.idl
    Modules/webxr/XRSessionMode.idl
    Modules/webxr/XRSubImage.idl
    Modules/webxr/XRTargetRayMode.idl
    Modules/webxr/XRTextureType.idl
    Modules/webxr/XRTransientInputHitTestOptionsInit.idl
    Modules/webxr/XRVisibilityState.idl
    Modules/webxr/XRWebGLBinding.idl
    Modules/webxr/XRWebGLLayerInit.idl
    Modules/webxr/XRWebGLSubImage.idl
)

list(APPEND WebCore_NON_SVG_IDL_FILES
    Modules/ShapeDetection/BarcodeDetector.idl
    Modules/ShapeDetection/BarcodeDetectorOptions.idl
    Modules/ShapeDetection/BarcodeFormat.idl
    Modules/ShapeDetection/DetectedBarcode.idl
    Modules/ShapeDetection/DetectedFace.idl
    Modules/ShapeDetection/DetectedText.idl
    Modules/ShapeDetection/FaceDetector.idl
    Modules/ShapeDetection/FaceDetectorOptions.idl
    Modules/ShapeDetection/Landmark.idl
    Modules/ShapeDetection/LandmarkType.idl
    Modules/ShapeDetection/Point2D.idl
    Modules/ShapeDetection/TextDetector.idl

    Modules/WebGPU/GPU.idl
    Modules/WebGPU/GPUAdapter.idl
    Modules/WebGPU/GPUAdapterInfo.idl
    Modules/WebGPU/GPUAddressMode.idl
    Modules/WebGPU/GPUAutoLayoutMode.idl
    Modules/WebGPU/GPUBindGroup.idl
    Modules/WebGPU/GPUBindGroupDescriptor.idl
    Modules/WebGPU/GPUBindGroupEntry.idl
    Modules/WebGPU/GPUBindGroupLayout.idl
    Modules/WebGPU/GPUBindGroupLayoutDescriptor.idl
    Modules/WebGPU/GPUBindGroupLayoutEntry.idl
    Modules/WebGPU/GPUBlendComponent.idl
    Modules/WebGPU/GPUBlendFactor.idl
    Modules/WebGPU/GPUBlendOperation.idl
    Modules/WebGPU/GPUBlendState.idl
    Modules/WebGPU/GPUBuffer.idl
    Modules/WebGPU/GPUBufferBinding.idl
    Modules/WebGPU/GPUBufferBindingLayout.idl
    Modules/WebGPU/GPUBufferBindingType.idl
    Modules/WebGPU/GPUBufferDescriptor.idl
    Modules/WebGPU/GPUBufferMapState.idl
    Modules/WebGPU/GPUBufferUsage.idl
    Modules/WebGPU/GPUCanvasAlphaMode.idl
    Modules/WebGPU/GPUCanvasConfiguration.idl
    Modules/WebGPU/GPUCanvasToneMapping.idl
    Modules/WebGPU/GPUCanvasToneMappingMode.idl
    Modules/WebGPU/GPUColorDict.idl
    Modules/WebGPU/GPUColorTargetState.idl
    Modules/WebGPU/GPUColorWrite.idl
    Modules/WebGPU/GPUCommandBuffer.idl
    Modules/WebGPU/GPUCommandBufferDescriptor.idl
    Modules/WebGPU/GPUCommandEncoder.idl
    Modules/WebGPU/GPUCommandEncoderDescriptor.idl
    Modules/WebGPU/GPUCompareFunction.idl
    Modules/WebGPU/GPUCompilationInfo.idl
    Modules/WebGPU/GPUCompilationMessage.idl
    Modules/WebGPU/GPUCompilationMessageType.idl
    Modules/WebGPU/GPUComputePassDescriptor.idl
    Modules/WebGPU/GPUComputePassEncoder.idl
    Modules/WebGPU/GPUComputePassTimestampWrites.idl
    Modules/WebGPU/GPUComputePipeline.idl
    Modules/WebGPU/GPUComputePipelineDescriptor.idl
    Modules/WebGPU/GPUCullMode.idl
    Modules/WebGPU/GPUDepthStencilState.idl
    Modules/WebGPU/GPUDevice.idl
    Modules/WebGPU/GPUDeviceDescriptor.idl
    Modules/WebGPU/GPUDeviceLostInfo.idl
    Modules/WebGPU/GPUDeviceLostReason.idl
    Modules/WebGPU/GPUDrawElementImageDestination.idl
    Modules/WebGPU/GPUDrawElementImageSource.idl
    Modules/WebGPU/GPUError.idl
    Modules/WebGPU/GPUErrorFilter.idl
    Modules/WebGPU/GPUExtent3DDict.idl
    Modules/WebGPU/GPUExternalTexture.idl
    Modules/WebGPU/GPUExternalTextureBindingLayout.idl
    Modules/WebGPU/GPUExternalTextureDescriptor.idl
    Modules/WebGPU/GPUFeatureName.idl
    Modules/WebGPU/GPUFilterMode.idl
    Modules/WebGPU/GPUFragmentState.idl
    Modules/WebGPU/GPUFrontFace.idl
    Modules/WebGPU/GPUImageCopyBuffer.idl
    Modules/WebGPU/GPUImageCopyExternalImage.idl
    Modules/WebGPU/GPUImageCopyTexture.idl
    Modules/WebGPU/GPUImageCopyTextureTagged.idl
    Modules/WebGPU/GPUImageDataLayout.idl
    Modules/WebGPU/GPUIndexFormat.idl
    Modules/WebGPU/GPUInternalError.idl
    Modules/WebGPU/GPULoadOp.idl
    Modules/WebGPU/GPUMapMode.idl
    Modules/WebGPU/GPUMipmapFilterMode.idl
    Modules/WebGPU/GPUMultisampleState.idl
    Modules/WebGPU/GPUObjectDescriptorBase.idl
    Modules/WebGPU/GPUOrigin2DDict.idl
    Modules/WebGPU/GPUOrigin3DDict.idl
    Modules/WebGPU/GPUOutOfMemoryError.idl
    Modules/WebGPU/GPUPipelineDescriptorBase.idl
    Modules/WebGPU/GPUPipelineError.idl
    Modules/WebGPU/GPUPipelineErrorInit.idl
    Modules/WebGPU/GPUPipelineErrorReason.idl
    Modules/WebGPU/GPUPipelineLayout.idl
    Modules/WebGPU/GPUPipelineLayoutDescriptor.idl
    Modules/WebGPU/GPUPowerPreference.idl
    Modules/WebGPU/GPUPrimitiveState.idl
    Modules/WebGPU/GPUPrimitiveTopology.idl
    Modules/WebGPU/GPUProgrammableStage.idl
    Modules/WebGPU/GPUQuerySet.idl
    Modules/WebGPU/GPUQuerySetDescriptor.idl
    Modules/WebGPU/GPUQueryType.idl
    Modules/WebGPU/GPUQueue.idl
    Modules/WebGPU/GPUQueueDescriptor.idl
    Modules/WebGPU/GPURenderBundle.idl
    Modules/WebGPU/GPURenderBundleDescriptor.idl
    Modules/WebGPU/GPURenderBundleEncoder.idl
    Modules/WebGPU/GPURenderBundleEncoderDescriptor.idl
    Modules/WebGPU/GPURenderPassColorAttachment.idl
    Modules/WebGPU/GPURenderPassDepthStencilAttachment.idl
    Modules/WebGPU/GPURenderPassDescriptor.idl
    Modules/WebGPU/GPURenderPassEncoder.idl
    Modules/WebGPU/GPURenderPassLayout.idl
    Modules/WebGPU/GPURenderPassTimestampWrites.idl
    Modules/WebGPU/GPURenderPipeline.idl
    Modules/WebGPU/GPURenderPipelineDescriptor.idl
    Modules/WebGPU/GPURequestAdapterOptions.idl
    Modules/WebGPU/GPUSampler.idl
    Modules/WebGPU/GPUSamplerBindingLayout.idl
    Modules/WebGPU/GPUSamplerBindingType.idl
    Modules/WebGPU/GPUSamplerDescriptor.idl
    Modules/WebGPU/GPUShaderModule.idl
    Modules/WebGPU/GPUShaderModuleCompilationHint.idl
    Modules/WebGPU/GPUShaderModuleDescriptor.idl
    Modules/WebGPU/GPUShaderStage.idl
    Modules/WebGPU/GPUStencilFaceState.idl
    Modules/WebGPU/GPUStencilOperation.idl
    Modules/WebGPU/GPUStorageTextureAccess.idl
    Modules/WebGPU/GPUStorageTextureBindingLayout.idl
    Modules/WebGPU/GPUStoreOp.idl
    Modules/WebGPU/GPUSupportedFeatures.idl
    Modules/WebGPU/GPUSupportedLimits.idl
    Modules/WebGPU/GPUTexture.idl
    Modules/WebGPU/GPUTextureAspect.idl
    Modules/WebGPU/GPUTextureBindingLayout.idl
    Modules/WebGPU/GPUTextureDescriptor.idl
    Modules/WebGPU/GPUTextureDimension.idl
    Modules/WebGPU/GPUTextureFormat.idl
    Modules/WebGPU/GPUTextureSampleType.idl
    Modules/WebGPU/GPUTextureUsage.idl
    Modules/WebGPU/GPUTextureView.idl
    Modules/WebGPU/GPUTextureViewDescriptor.idl
    Modules/WebGPU/GPUTextureViewDimension.idl
    Modules/WebGPU/GPUUncapturedErrorEvent.idl
    Modules/WebGPU/GPUUncapturedErrorEventInit.idl
    Modules/WebGPU/GPUValidationError.idl
    Modules/WebGPU/GPUVertexAttribute.idl
    Modules/WebGPU/GPUVertexBufferLayout.idl
    Modules/WebGPU/GPUVertexFormat.idl
    Modules/WebGPU/GPUVertexState.idl
    Modules/WebGPU/GPUVertexStepMode.idl
    Modules/WebGPU/WGSLLanguageFeatures.idl
)

set(WebCore_SUPPLEMENTAL_IDL_FILES
    Modules/WebGPU/GPUCommandsMixin.idl
    Modules/WebGPU/GPUDebugCommandsMixin.idl
    Modules/WebGPU/GPUDeviceError.idl
    Modules/WebGPU/GPUDeviceLost.idl
    Modules/WebGPU/GPUDeviceUncapturedError.idl
    Modules/WebGPU/GPUObjectBase.idl
    Modules/WebGPU/GPUPipelineBase.idl
    Modules/WebGPU/GPUProgrammablePassEncoder.idl
    Modules/WebGPU/GPURenderEncoderBase.idl
    Modules/WebGPU/NavigatorGPU.idl

    Modules/async-clipboard/Navigator+Clipboard.idl

    Modules/audiosession/Navigator+AudioSession.idl

    Modules/badge/NavigatorBadge.idl

    Modules/beacon/Navigator+Beacon.idl

    Modules/cache/WindowOrWorkerGlobalScope+Caches.idl

    Modules/contact-picker/Navigator+Contacts.idl

    Modules/cookie-store/DOMWindow+CookieStore.idl

    Modules/credentialmanagement/Navigator+Credentials.idl

    Modules/documentpip/DOMWindow+DocumentPictureInPicture.idl

    Modules/encryptedmedia/Navigator+EME.idl

    Modules/entriesapi/HTMLInputElement+EntriesAPI.idl

    Modules/fetch/FetchBody.idl
    Modules/fetch/WindowOrWorkerGlobalScope+Fetch.idl

    Modules/filesystem/StorageManager+FileSystem.idl

    Modules/gamepad/Navigator+Gamepad.idl
    Modules/gamepad/WindowEventHandlers+Gamepad.idl

    Modules/geolocation/Navigator+Geolocation.idl

    Modules/indexeddb/WindowOrWorkerGlobalScope+IndexedDatabase.idl

    Modules/mediacapabilities/Navigator+MediaCapabilities.idl
    Modules/mediacapabilities/WorkerNavigator+MediaCapabilities.idl

    Modules/mediacontrols/DOMWindow+MediaControls.idl

    Modules/mediasession/MediaMetadataPlaylistMixin.idl
    Modules/mediasession/MediaSessionCoordinatorMixin.idl
    Modules/mediasession/MediaSessionPlaylistMixin.idl
    Modules/mediasession/Navigator+MediaSession.idl

    Modules/mediasource/AudioTrack+MediaSource.idl
    Modules/mediasource/DOMURL+MediaSource.idl
    Modules/mediasource/TextTrack+MediaSource.idl
    Modules/mediasource/VideoTrack+MediaSource.idl

    Modules/mediastream/Navigator+MediaDevices.idl
    Modules/mediastream/RTCRtpReceiver+Transform.idl
    Modules/mediastream/RTCRtpScriptTransformProvider.idl
    Modules/mediastream/RTCRtpSender+Transform.idl

    Modules/permissions/Navigator+Permissions.idl
    Modules/permissions/WorkerNavigator+Permissions.idl

    Modules/pictureinpicture/Document+PictureInPicture.idl
    Modules/pictureinpicture/DocumentOrShadowRoot+PictureInPicture.idl
    Modules/pictureinpicture/HTMLVideoElement+PictureInPicture.idl

    Modules/push-api/ServiceWorkerGlobalScope+PushAPI.idl
    Modules/push-api/ServiceWorkerRegistration+PushAPI.idl
    Modules/push-api/WindowPush.idl

    Modules/remoteplayback/HTMLMediaElement+RemotePlayback.idl

    Modules/screen-wake-lock/Navigator+ScreenWakeLock.idl

    Modules/speech/DOMWindow+SpeechSynthesis.idl

    Modules/streams/GenericTransformStream.idl

    Modules/web-locks/NavigatorLocks.idl

    Modules/webdatabase/DOMWindow+WebDatabase.idl

    Modules/webdriver/Navigator+WebDriver.idl

    Modules/webxr/Navigator+WebXR.idl
    Modules/webxr/WebXRFrame+HandInput.idl
    Modules/webxr/WebXRFrame+HitTest.idl
    Modules/webxr/WebXRFrame+PlaneDetection.idl
    Modules/webxr/WebXRInputSource+Gamepad.idl
    Modules/webxr/WebXRInputSource+HandInput.idl
    Modules/webxr/WebXRRenderState+Layers.idl
    Modules/webxr/WebXRSession+AR.idl
    Modules/webxr/WebXRSession+HitTest.idl
    Modules/webxr/WebXRSession+PlaneDetection.idl
    Modules/webxr/WebXRSession+Layers.idl

    accessibility/AccessibilityRole.idl
    accessibility/AriaAttributes.idl

    animation/Animatable.idl
    animation/AnimationFrameProvider.idl
    animation/Document+WebAnimations.idl
    animation/DocumentOrShadowRoot+WebAnimations.idl
    animation/GlobalEventHandlers+CSSAnimations.idl
    animation/GlobalEventHandlers+CSSTransitions.idl

    css/CSSStyleRule+Typedom.idl
    css/DOMCSSNamespace+CSSNumericFactory.idl
    css/DOMCSSNamespace+CSSPainting.idl
    css/DOMCSSNamespace+CSSPropertiesandValues.idl
    css/ElementCSSInlineStyle+Typedom.idl
    css/ElementCSSInlineStyle.idl
    css/FontFaceSource.idl
    css/LinkStyle.idl

    dom/ChildNode.idl
    dom/Document+CSSOMView.idl
    dom/Document+CaretPositionFromPoint.idl
    dom/Document+Fullscreen.idl
    dom/Document+HTML.idl
    dom/Document+HTMLObsolete.idl
    dom/Document+Immersive.idl
    dom/Document+PageVisibility.idl
    dom/Document+PointerLock.idl
    dom/Document+Selection.idl
    dom/Document+StorageAccess.idl
    dom/Document+Touch.idl
    dom/Document+UndoMananger.idl
    dom/Document+ViewTransition.idl
    dom/DocumentAndElementEventHandlers.idl
    dom/DocumentOrShadowRoot+CSSOM.idl
    dom/DocumentOrShadowRoot+Fullscreen.idl
    dom/DocumentOrShadowRoot+PointerLock.idl
    dom/DocumentOrShadowRoot.idl
    dom/Element+CSSOMView.idl
    dom/Element+DOMParsing.idl
    dom/Element+Fullscreen.idl
    dom/Element+PointerEvents.idl
    dom/Element+PointerLock.idl
    dom/Element+Typedom.idl
    dom/Element+VolumetricScene.idl
    dom/ElementContentEditable.idl
    dom/GlobalEventHandlers+PointerEvents.idl
    dom/GlobalEventHandlers+Selection.idl
    dom/GlobalEventHandlers.idl
    dom/InnerHTML.idl
    dom/NavigatorMaxTouchPoints.idl
    dom/NonDocumentTypeChildNode.idl
    dom/NonElementParentNode.idl
    dom/ParentNode.idl
    dom/Range+CSSOMView.idl
    dom/Range+DOMParsing.idl
    dom/Slotable.idl
    dom/ViewTransition+Types.idl
    dom/WindowOrWorkerGlobalScope+Scheduler.idl
    dom/WindowOrWorkerGlobalScope+TrustedTypes.idl

    html/HTMLBodyElement+Compat.idl
    html/HTMLElement+CSSOMView.idl
    html/HTMLHyperlinkElementUtils.idl
    html/HTMLImageElement+CSSOMView.idl
    html/HTMLMediaElement+AudioOutput.idl
    html/HTMLOrSVGOrMathMLElement.idl
    html/HTMLVideoElement+CaptionDisplaySettings.idl
    html/HTMLVideoElement+RequestVideoFrameCallback.idl
    html/HyperlinkElementUtils.idl
    html/PopoverInvokerElement.idl

    html/canvas/CanvasCompositing.idl
    html/canvas/CanvasDrawElementImage.idl
    html/canvas/CanvasDrawElementImageOptions.idl
    html/canvas/CanvasDrawImage.idl
    html/canvas/CanvasDrawPath.idl
    html/canvas/CanvasFillStrokeStyles.idl
    html/canvas/CanvasFilters.idl
    html/canvas/CanvasImageData.idl
    html/canvas/CanvasImageSmoothing.idl
    html/canvas/CanvasLayers.idl
    html/canvas/CanvasPath.idl
    html/canvas/CanvasPathDrawingStyles.idl
    html/canvas/CanvasRect.idl
    html/canvas/CanvasSettings.idl
    html/canvas/CanvasShadowStyles.idl
    html/canvas/CanvasState.idl
    html/canvas/CanvasText.idl
    html/canvas/CanvasTextDrawingStyles.idl
    html/canvas/CanvasTextRendering.idl
    html/canvas/CanvasTransform.idl
    html/canvas/CanvasUserInterface.idl
    html/canvas/WebGLRenderingContextBase.idl

    page/DOMWindow+CSSOM.idl
    page/DOMWindow+CSSOMView.idl
    page/DOMWindow+Compat.idl
    page/DOMWindow+DeviceMotion.idl
    page/DOMWindow+DeviceOrientation.idl
    page/DOMWindow+RequestIdleCallback.idl
    page/DOMWindow+Selection.idl
    page/DOMWindow+Viewport.idl
    page/DOMWindow+VisualViewport.idl
    page/Navigator+LoginStatus.idl
    page/Navigator+UserActivation.idl
    page/NavigatorCookies.idl
    page/NavigatorGlobalPrivacyControl.idl
    page/NavigatorID.idl
    page/NavigatorLanguage.idl
    page/NavigatorOnLine.idl
    page/NavigatorPlugins.idl
    page/NavigatorServiceWorker.idl
    page/NavigatorShare.idl
    page/NavigatorStorage.idl
    page/NavigatorUA.idl
    page/PaintTimingMixin.idl
    page/Performance+EventCounts.idl
    page/Performance+NavigationTiming.idl
    page/Performance+PerformanceTimeline.idl
    page/Performance+ResourceTiming.idl
    page/Performance+UserTiming.idl
    page/WindowEventHandlers.idl
    page/WindowLocalStorage.idl
    page/WindowOrWorkerGlobalScope+Crypto.idl
    page/WindowOrWorkerGlobalScope+Performance.idl
    page/WindowOrWorkerGlobalScope.idl
    page/WindowSessionStorage.idl

    svg/Document+SVG.idl
    svg/SVGFilterPrimitiveStandardAttributes.idl
    svg/SVGFitToViewBox.idl
    svg/SVGTests.idl
    svg/SVGURIReference.idl
    svg/SVGZoomAndPan.idl

    workers/AbstractWorker.idl

    workers/service/background-fetch/ServiceWorkerGlobalScope+BackgroundFetchAPI.idl
    workers/service/background-fetch/ServiceWorkerRegistration+BackgroundFetchAPI.idl

    xml/XPathEvaluatorBase.idl
)

# Apple Internal build uses separate touch events IDLs.
if (USE_APPLE_INTERNAL_SDK)
    list(REMOVE_ITEM WebCore_NON_SVG_IDL_FILES
        dom/Touch.idl
        dom/TouchEvent.idl
        dom/TouchList.idl
    )
    list(REMOVE_ITEM WebCore_SUPPLEMENTAL_IDL_FILES
        dom/Document+Touch.idl
    )
    list(APPEND WebCore_NON_SVG_IDL_FILES
        ${WebKitAdditions_HEADERS_DIR}/GestureEvent.idl
        ${WebKitAdditions_HEADERS_DIR}/Touch.idl
        ${WebKitAdditions_HEADERS_DIR}/TouchEvent.idl
        ${WebKitAdditions_HEADERS_DIR}/TouchList.idl
    )
    list(APPEND WebCore_SUPPLEMENTAL_IDL_FILES
        ${WebKitAdditions_FRAMEWORK_HEADERS_DIR}/WebKitAdditions/DocumentTouch.idl
    )
    set(WebCore_UNIFIED_SOURCE_EXCLUDES
        dom/DocumentTouch.cpp
        dom/Touch.cpp
        dom/TouchEvent.cpp
        dom/TouchList.cpp
    )
endif ()

set(WebCore_IDL_FILES
    ${WebCore_NON_SVG_IDL_FILES}
    ${WebCore_SVG_IDL_FILES}
)

set(WebCore_CSS_PROPERTY_NAMES
    ${WEBCORE_DIR}/css/CSSProperties.json
)

set(WebCore_CSS_VALUE_KEYWORDS
    ${WEBCORE_DIR}/css/CSSValueKeywords.in
)

set(WebCore_CSS_PSEUDO_SELECTORS
    ${WEBCORE_DIR}/css/CSSPseudoSelectors.json
)

set(WebCore_USER_AGENT_STYLE_SHEETS
    ${WEBCORE_DIR}/css/counterStyles.css
    ${WEBCORE_DIR}/css/fullscreen.css
    ${WEBCORE_DIR}/css/horizontalFormControls.css
    ${WEBCORE_DIR}/css/html.css
    ${WEBCORE_DIR}/css/htmlSwitchControl.css
    ${WEBCORE_DIR}/css/mathml.css
    ${WEBCORE_DIR}/css/mathmlCoreExtras.css
    ${WEBCORE_DIR}/css/mathmlCoreMathvariant.css
    ${WEBCORE_DIR}/css/mathmlFontSizeMath.css
    ${WEBCORE_DIR}/css/mathmlLegacyFontSizeMath.css
    ${WEBCORE_DIR}/css/popover.css
    ${WEBCORE_DIR}/css/quirks.css
    ${WEBCORE_DIR}/css/selectMultipleAndListBox.css
    ${WEBCORE_DIR}/css/svg.css
    ${WEBCORE_DIR}/css/viewTransitions.css
    ${WEBCORE_DIR}/html/shadow/attachmentElementInlineProgressShadow.css
    ${WEBCORE_DIR}/html/shadow/attachmentElementShadow.css
    ${WEBCORE_DIR}/html/shadow/detailsElementShadow.css
    ${WEBCORE_DIR}/html/shadow/imageOverlay.css
    ${WEBCORE_DIR}/html/shadow/meterElementShadow.css
    ${WEBCORE_DIR}/html/shadow/spatialImageControls.css
)

set(WebCore_LIBRARIES
    ICU::uc
    LibXml2::LibXml2
    SQLite3::SQLite3
    ZLIB::ZLIB
)
set(WebCore_FRAMEWORKS
    JavaScriptCore
    PAL
    WTF
    bmalloc
)
if (USE_APPLE_INTERNAL_SDK)
    list(APPEND WebCore_FRAMEWORKS WebKitAdditions)
    list(APPEND WebCore_PRIVATE_INCLUDE_DIRECTORIES ${WebKitAdditions_HEADERS_DIR})
endif ()

if (ENABLE_XSLT)
    list(APPEND WebCore_LIBRARIES LibXslt::LibXslt)
endif ()

if (UNIX AND NOT APPLE)
    check_function_exists(shm_open SHM_OPEN_EXISTS)
    if (NOT SHM_OPEN_EXISTS)
        set(CMAKE_REQUIRED_LIBRARIES rt)
        check_function_exists(shm_open SHM_OPEN_REQUIRES_LIBRT)
        if (SHM_OPEN_REQUIRES_LIBRT)
            list(APPEND WebCore_PRIVATE_LIBRARIES rt)
        endif ()
        unset(CMAKE_REQUIRED_LIBRARIES)
    endif ()
endif ()

# For platforms that want to use system-provided OpenGL (ES) / EGL headers,
# these include directories, libraries or definitions need to be
# added before the ANGLE directories.
if (USE_ANGLE_EGL)
    list(APPEND WebCore_LIBRARIES
        ANGLE::EGL
        ANGLE::GLES
    )
elseif (USE_LIBEPOXY)
    list(APPEND WebCore_LIBRARIES Epoxy::Epoxy)
else ()
    list(APPEND WebCore_LIBRARIES OpenGL::GLES)

    list(APPEND WebCore_SYSTEM_INCLUDE_DIRECTORIES
        ${EGL_INCLUDE_DIRS}
    )
    list(APPEND WebCore_LIBRARIES
        ${EGL_LIBRARIES}
    )
    add_definitions(${EGL_DEFINITIONS})
endif ()

set(WebCoreTestSupport_FRAMEWORKS ${WebCore_FRAMEWORKS})
set(WebCoreTestSupport_DEPENDENCIES WebCoreTestSupportBindings)
set(WebCoreTestSupport_PRIVATE_HEADERS
    testing/TestPage.h

    testing/js/WebCoreTestSupport.h
)

if (ENABLE_LEGACY_ENCRYPTED_MEDIA)
    list(APPEND WebCore_SOURCES
        Modules/encryptedmedia/legacy/LegacyCDM.cpp
        Modules/encryptedmedia/legacy/LegacyCDMPrivateClearKey.cpp
        Modules/encryptedmedia/legacy/LegacyCDMPrivateMediaPlayer.cpp
        Modules/encryptedmedia/legacy/LegacyCDMSessionClearKey.cpp

        Modules/encryptedmedia/legacy/WebKitMediaKeyMessageEvent.cpp
        Modules/encryptedmedia/legacy/WebKitMediaKeyNeededEvent.cpp
        Modules/encryptedmedia/legacy/WebKitMediaKeySession.cpp
        Modules/encryptedmedia/legacy/WebKitMediaKeys.cpp
    )
    list(APPEND WebCoreTestSupport_SOURCES
        testing/LegacyMockCDM.cpp
    )
endif ()

list(APPEND WebCore_IDL_FILES
    Modules/encryptedmedia/legacy/WebKitMediaKeyMessageEvent.idl
    Modules/encryptedmedia/legacy/WebKitMediaKeyNeededEvent.idl
    Modules/encryptedmedia/legacy/WebKitMediaKeySession.idl
    Modules/encryptedmedia/legacy/WebKitMediaKeys.idl

    html/WebKitMediaKeyError.idl
)

if (ENABLE_ENCRYPTED_MEDIA)
    list(APPEND WebCore_SOURCES
        Modules/encryptedmedia/CDM.cpp
        Modules/encryptedmedia/InitDataRegistry.cpp
        Modules/encryptedmedia/MediaKeyMessageEvent.cpp
        Modules/encryptedmedia/MediaKeySession.cpp
        Modules/encryptedmedia/MediaKeyStatusMap.cpp
        Modules/encryptedmedia/MediaKeySystemAccess.cpp
        Modules/encryptedmedia/MediaKeySystemController.cpp
        Modules/encryptedmedia/MediaKeySystemRequest.cpp
        Modules/encryptedmedia/MediaKeys.cpp
        Modules/encryptedmedia/NavigatorEME.cpp

        html/MediaEncryptedEvent.cpp
    )

    list(APPEND WebCore_PRIVATE_INCLUDE_DIRECTORIES
        "${WEBCORE_DIR}/platform/encryptedmedia/clearkey"
    )
endif ()

list(APPEND WebCore_CSS_VALUE_KEYWORDS
    ${WEBCORE_DIR}/css/SVGCSSValueKeywords.in
)

if (ENABLE_WEBGL)
    list(APPEND WebCore_SOURCES
        html/canvas/ANGLEInstancedArrays.cpp
        html/canvas/EXTBlendMinMax.cpp
        html/canvas/EXTClipControl.cpp
        html/canvas/EXTColorBufferFloat.cpp
        html/canvas/EXTColorBufferHalfFloat.cpp
        html/canvas/EXTConservativeDepth.cpp
        html/canvas/EXTDepthClamp.cpp
        html/canvas/EXTDisjointTimerQuery.cpp
        html/canvas/EXTDisjointTimerQueryWebGL2.cpp
        html/canvas/EXTFloatBlend.cpp
        html/canvas/EXTFragDepth.cpp
        html/canvas/EXTPolygonOffsetClamp.cpp
        html/canvas/EXTRenderSnorm.cpp
        html/canvas/EXTShaderTextureLOD.cpp
        html/canvas/EXTTextureCompressionBPTC.cpp
        html/canvas/EXTTextureCompressionRGTC.cpp
        html/canvas/EXTTextureFilterAnisotropic.cpp
        html/canvas/EXTTextureMirrorClampToEdge.cpp
        html/canvas/EXTTextureNorm16.cpp
        html/canvas/EXTsRGB.cpp
        html/canvas/KHRParallelShaderCompile.cpp
        html/canvas/NVShaderNoperspectiveInterpolation.cpp
        html/canvas/OESDrawBuffersIndexed.cpp
        html/canvas/OESElementIndexUint.cpp
        html/canvas/OESFBORenderMipmap.cpp
        html/canvas/OESSampleVariables.cpp
        html/canvas/OESShaderMultisampleInterpolation.cpp
        html/canvas/OESStandardDerivatives.cpp
        html/canvas/OESTextureFloat.cpp
        html/canvas/OESTextureFloatLinear.cpp
        html/canvas/OESTextureHalfFloat.cpp
        html/canvas/OESTextureHalfFloatLinear.cpp
        html/canvas/OESVertexArrayObject.cpp
        html/canvas/WebGL2RenderingContext.cpp
        html/canvas/WebGLBlendFuncExtended.cpp
        html/canvas/WebGLBuffer.cpp
        html/canvas/WebGLClipCullDistance.cpp
        html/canvas/WebGLColorBufferFloat.cpp
        html/canvas/WebGLCompressedTextureASTC.cpp
        html/canvas/WebGLCompressedTextureETC.cpp
        html/canvas/WebGLCompressedTextureETC1.cpp
        html/canvas/WebGLCompressedTexturePVRTC.cpp
        html/canvas/WebGLCompressedTextureS3TC.cpp
        html/canvas/WebGLCompressedTextureS3TCsRGB.cpp
        html/canvas/WebGLContextEvent.cpp
        html/canvas/WebGLDebugRendererInfo.cpp
        html/canvas/WebGLDebugShaders.cpp
        html/canvas/WebGLDefaultFramebuffer.cpp
        html/canvas/WebGLDepthTexture.cpp
        html/canvas/WebGLDrawBuffers.cpp
        html/canvas/WebGLDrawInstancedBaseVertexBaseInstance.cpp
        html/canvas/WebGLFramebuffer.cpp
        html/canvas/WebGLLoseContext.cpp
        html/canvas/WebGLMultiDraw.cpp
        html/canvas/WebGLMultiDrawInstancedBaseVertexBaseInstance.cpp
        html/canvas/WebGLObject.cpp
        html/canvas/WebGLPolygonMode.cpp
        html/canvas/WebGLProgram.cpp
        html/canvas/WebGLProvokingVertex.cpp
        html/canvas/WebGLQuery.cpp
        html/canvas/WebGLRenderSharedExponent.cpp
        html/canvas/WebGLRenderbuffer.cpp
        html/canvas/WebGLRenderingContext.cpp
        html/canvas/WebGLRenderingContextBase.cpp
        html/canvas/WebGLSampler.cpp
        html/canvas/WebGLShader.cpp
        html/canvas/WebGLShaderPrecisionFormat.cpp
        html/canvas/WebGLStencilTexturing.cpp
        html/canvas/WebGLSync.cpp
        html/canvas/WebGLTexture.cpp
        html/canvas/WebGLTimerQueryEXT.cpp
        html/canvas/WebGLTransformFeedback.cpp
        html/canvas/WebGLUniformLocation.cpp
        html/canvas/WebGLUtilities.cpp
        html/canvas/WebGLVertexArrayObject.cpp
        html/canvas/WebGLVertexArrayObjectBase.cpp
        html/canvas/WebGLVertexArrayObjectOES.cpp
    )
endif ()

list(APPEND WebCore_IDL_FILES
    html/canvas/ANGLEInstancedArrays.idl
    html/canvas/EXTBlendMinMax.idl
    html/canvas/EXTClipControl.idl
    html/canvas/EXTColorBufferFloat.idl
    html/canvas/EXTColorBufferHalfFloat.idl
    html/canvas/EXTConservativeDepth.idl
    html/canvas/EXTDepthClamp.idl
    html/canvas/EXTDisjointTimerQuery.idl
    html/canvas/EXTDisjointTimerQueryWebGL2.idl
    html/canvas/EXTFloatBlend.idl
    html/canvas/EXTFragDepth.idl
    html/canvas/EXTPolygonOffsetClamp.idl
    html/canvas/EXTRenderSnorm.idl
    html/canvas/EXTShaderTextureLOD.idl
    html/canvas/EXTTextureCompressionBPTC.idl
    html/canvas/EXTTextureCompressionRGTC.idl
    html/canvas/EXTTextureFilterAnisotropic.idl
    html/canvas/EXTTextureMirrorClampToEdge.idl
    html/canvas/EXTTextureNorm16.idl
    html/canvas/EXTsRGB.idl
    html/canvas/GPUCanvasContext.idl
    html/canvas/KHRParallelShaderCompile.idl
    html/canvas/NVShaderNoperspectiveInterpolation.idl
    html/canvas/OESDrawBuffersIndexed.idl
    html/canvas/OESElementIndexUint.idl
    html/canvas/OESFBORenderMipmap.idl
    html/canvas/OESSampleVariables.idl
    html/canvas/OESShaderMultisampleInterpolation.idl
    html/canvas/OESStandardDerivatives.idl
    html/canvas/OESTextureFloat.idl
    html/canvas/OESTextureFloatLinear.idl
    html/canvas/OESTextureHalfFloat.idl
    html/canvas/OESTextureHalfFloatLinear.idl
    html/canvas/OESVertexArrayObject.idl
    html/canvas/WebGL2RenderingContext.idl
    html/canvas/WebGLActiveInfo.idl
    html/canvas/WebGLBlendFuncExtended.idl
    html/canvas/WebGLBuffer.idl
    html/canvas/WebGLClipCullDistance.idl
    html/canvas/WebGLColorBufferFloat.idl
    html/canvas/WebGLCompressedTextureASTC.idl
    html/canvas/WebGLCompressedTextureETC.idl
    html/canvas/WebGLCompressedTextureETC1.idl
    html/canvas/WebGLCompressedTexturePVRTC.idl
    html/canvas/WebGLCompressedTextureS3TC.idl
    html/canvas/WebGLCompressedTextureS3TCsRGB.idl
    html/canvas/WebGLContextAttributes.idl
    html/canvas/WebGLContextEvent.idl
    html/canvas/WebGLCopyElementImageConfig.idl
    html/canvas/WebGLDebugRendererInfo.idl
    html/canvas/WebGLDebugShaders.idl
    html/canvas/WebGLDepthTexture.idl
    html/canvas/WebGLDrawBuffers.idl
    html/canvas/WebGLDrawInstancedBaseVertexBaseInstance.idl
    html/canvas/WebGLFramebuffer.idl
    html/canvas/WebGLLoseContext.idl
    html/canvas/WebGLMultiDraw.idl
    html/canvas/WebGLMultiDrawInstancedBaseVertexBaseInstance.idl
    html/canvas/WebGLPolygonMode.idl
    html/canvas/WebGLProgram.idl
    html/canvas/WebGLProvokingVertex.idl
    html/canvas/WebGLQuery.idl
    html/canvas/WebGLRenderSharedExponent.idl
    html/canvas/WebGLRenderbuffer.idl
    html/canvas/WebGLRenderingContext.idl
    html/canvas/WebGLSampler.idl
    html/canvas/WebGLShader.idl
    html/canvas/WebGLShaderPrecisionFormat.idl
    html/canvas/WebGLStencilTexturing.idl
    html/canvas/WebGLSync.idl
    html/canvas/WebGLTexture.idl
    html/canvas/WebGLTimerQueryEXT.idl
    html/canvas/WebGLTransformFeedback.idl
    html/canvas/WebGLUniformLocation.idl
    html/canvas/WebGLVertexArrayObject.idl
    html/canvas/WebGLVertexArrayObjectOES.idl
)

if (ENABLE_WEBGL)
    list(APPEND WebCore_SOURCES
        platform/graphics/FormatConverter.cpp
    )

    list(APPEND WebCore_PRIVATE_INCLUDE_DIRECTORIES
        ${WEBCORE_DIR}/platform/graphics/angle
    )
    list(APPEND WebCore_SOURCES
        platform/graphics/angle/ANGLEUtilities.cpp
        platform/graphics/angle/GraphicsContextGLANGLE.cpp
    )

    list(APPEND WebCore_PRIVATE_LIBRARIES ANGLE::GLES)
elseif (USE_ANGLE_EGL)
    list(APPEND WebCore_PRIVATE_INCLUDE_DIRECTORIES
        ${WEBCORE_DIR}/platform/graphics/angle
        ${WEBCORE_DIR}/platform/graphics/opengl
    )
endif ()

list(APPEND WebCore_IDL_FILES
    page/UserMessageHandler.idl
    page/UserMessageHandlersNamespace.idl
    page/WebKitNamespace.idl
)

if (ENABLE_USER_MESSAGE_HANDLERS)
    list(APPEND WebCore_SOURCES
        page/UserMessageHandler.cpp
        page/UserMessageHandlerDescriptor.cpp
        page/UserMessageHandlersNamespace.cpp
        page/WebKitNamespace.cpp
    )
endif ()

if (USE_LCMS)
    list(APPEND WebCore_PRIVATE_INCLUDE_DIRECTORIES
        "${WEBCORE_DIR}/platform/graphics/lcms"
    )

    list(APPEND WebCore_PRIVATE_FRAMEWORK_HEADERS
        platform/graphics/lcms/LCMSUniquePtr.h
    )

    list(APPEND WebCore_LIBRARIES LCMS2::LCMS2)
endif ()

if (USE_WOFF2)
    list(APPEND WebCore_LIBRARIES WOFF2::dec)
endif ()

if (USE_XDGMIME)
    list(APPEND WebCore_PRIVATE_INCLUDE_DIRECTORIES "${THIRDPARTY_DIR}/xdgmime/src")
    list(APPEND WebCore_LIBRARIES xdgmime)
endif ()

if (USE_LIBWEBRTC)
    add_definitions(-DWEBRTC_ALLOW_DEPRECATED_NAMESPACES)
    list(APPEND WebCore_SYSTEM_INCLUDE_DIRECTORIES
        "${THIRDPARTY_DIR}/libwebrtc/Source"
        "${THIRDPARTY_DIR}/libwebrtc/Source/webrtc"
        "${THIRDPARTY_DIR}/libwebrtc/Source/third_party/libvpx/source/libvpx"
        "${THIRDPARTY_DIR}/libwebrtc/Source/third_party/abseil-cpp"
    )
    list(APPEND WebCore_PRIVATE_INCLUDE_DIRECTORIES
        "${WEBCORE_DIR}/Modules/mediastream/libwebrtc"
        "${WEBCORE_DIR}/platform/libwebrtc"
        "${WEBCORE_DIR}/platform/mediastream/libwebrtc"
    )
    if (NOT APPLE)
        list(APPEND WebCore_LIBRARIES webrtc)
    endif ()
    list(APPEND WebCore_UNIFIED_SOURCE_LIST_FILES
        "platform/SourcesLibWebRTC.txt"
    )
endif ()

set(WebCoreTestSupport_PRIVATE_INCLUDE_DIRECTORIES
    "${WEBCORE_DIR}/platform/mock"
    "${WEBCORE_DIR}/testing"
    "${WEBCORE_DIR}/testing/js"
    "${WebCore_DERIVED_SOURCES_DIR}"
)

set(WebCoreTestSupport_IDL_INCLUDES
    testing
)

set(WebCoreTestSupport_IDL_FILES
    testing/InternalSettings.idl
    testing/Internals.idl
    testing/InternalsMapLike.idl
    testing/InternalsSetLike.idl
    testing/MallocStatistics.idl
    testing/MemoryInfo.idl
    testing/MockCDMFactory.idl
    testing/MockCaptionDisplaySettingsClientCallback.idl
    testing/MockContentFilterSettings.idl
    testing/MockMediaDeviceRoute.idl
    testing/MockMediaDeviceRouteController.idl
    testing/MockMediaDeviceRouteURLCallback.idl
    testing/MockPageOverlay.idl
    testing/MockPhoneNumberPossessionConfiguration.idl
    testing/MockWebAuthenticationConfiguration.idl
    testing/RequestedGPU.idl
    testing/ServiceWorkerInternals.idl
    testing/SimulatedWebGLContextEvent.idl
    testing/TypeConversions.idl
    testing/WorkerInternals.idl
)

list(APPEND WebCoreTestSupport_SOURCES
    bindings/js/JSMallocStatisticsCustom.cpp
    testing/EventTargetForTesting.cpp
    testing/InternalSettings.cpp
    testing/Internals.cpp
    testing/InternalsMapLike.cpp
    testing/InternalsSetLike.cpp
    testing/MockCDMFactory.cpp
    testing/MockCaptionDisplaySettingsClientCallback.cpp
    testing/MockGamepad.cpp
    testing/MockGamepadProvider.cpp
    testing/MockLibWebRTCPeerConnection.cpp
    testing/MockPageOverlay.cpp
    testing/MockPageOverlayClient.cpp
    testing/ServiceWorkerInternals.cpp
    testing/TestPage.cpp
    testing/WorkerInternals.cpp
    testing/js/WebCoreTestSupport.cpp
)

if (ENABLE_WEBXR)
    list(APPEND WebCoreTestSupport_IDL_FILES
        testing/FakeXRAnchorCreationCallback.idl
        testing/FakeXRAnchorCreationParameters.idl
        testing/FakeXRBoundsPoint.idl
        testing/FakeXRButtonStateInit.idl
        testing/FakeXRJointStateInit.idl
        testing/FakeXRInputSourceInit.idl
        testing/FakeXRRigidTransformInit.idl
        testing/FakeXRViewInit.idl
        testing/FakeXRWorldInit.idl
        testing/WebFakeXRAnchorController.idl
        testing/WebFakeXRDevice.idl
        testing/WebFakeXRInputController.idl
        testing/WebXRTest.idl
        testing/XRSimulateUserActivationFunction.idl
    )
    list(APPEND WebCoreTestSupport_SOURCES
        testing/WebFakeXRAnchorController.cpp
        testing/WebFakeXRDevice.cpp
        testing/WebFakeXRInputController.cpp
        testing/WebXRTest.cpp
    )
endif ()

# The style sheets below are concatenated into one sheet that every media element shares through
# the style sheet contents cache. Do not use CSS nesting in them: one nested rule makes the whole
# sheet uncacheable, and each media element would parse its own copy.
set(MODERN_MEDIA_CONTROLS_STYLE_SHEETS
    "${WEBCORE_DIR}/Modules/modern-media-controls/controls/activity-indicator.css"
    "${WEBCORE_DIR}/Modules/modern-media-controls/controls/airplay-button.css"
    "${WEBCORE_DIR}/Modules/modern-media-controls/controls/background-tint.css"
    "${WEBCORE_DIR}/Modules/modern-media-controls/controls/button.css"
    "${WEBCORE_DIR}/Modules/modern-media-controls/controls/buttons-container.css"
    "${WEBCORE_DIR}/Modules/modern-media-controls/controls/controls-bar.css"
    "${WEBCORE_DIR}/Modules/modern-media-controls/controls/inline-media-controls.css"
    "${WEBCORE_DIR}/Modules/modern-media-controls/controls/ios-inline-media-controls.css"
    "${WEBCORE_DIR}/Modules/modern-media-controls/controls/macos-fullscreen-media-controls.css"
    "${WEBCORE_DIR}/Modules/modern-media-controls/controls/macos-inline-media-controls.css"
)

if (USE_THEME_ADWAITA)
    list(APPEND MODERN_MEDIA_CONTROLS_STYLE_SHEETS
        "${WEBCORE_DIR}/Modules/modern-media-controls/controls/adwaita-inline-media-controls.css"
        "${WEBCORE_DIR}/Modules/modern-media-controls/controls/adwaita-fullscreen-media-controls.css"
    )
endif ()

list(APPEND MODERN_MEDIA_CONTROLS_STYLE_SHEETS
    "${WEBCORE_DIR}/Modules/modern-media-controls/controls/media-controls.css"
    "${WEBCORE_DIR}/Modules/modern-media-controls/controls/media-document.css"
    "${WEBCORE_DIR}/Modules/modern-media-controls/controls/metadata-container.css"
    "${WEBCORE_DIR}/Modules/modern-media-controls/controls/placard.css"
    "${WEBCORE_DIR}/Modules/modern-media-controls/controls/slider-base.css"
    "${WEBCORE_DIR}/Modules/modern-media-controls/controls/slider.css"
    "${WEBCORE_DIR}/Modules/modern-media-controls/controls/status-label.css"
    "${WEBCORE_DIR}/Modules/modern-media-controls/controls/text-tracks.css"
    "${WEBCORE_DIR}/Modules/modern-media-controls/controls/time-control.css"
    "${WEBCORE_DIR}/Modules/modern-media-controls/controls/time-label.css"
    "${WEBCORE_DIR}/Modules/modern-media-controls/controls/tvos-media-controls.css"
    "${WEBCORE_DIR}/Modules/modern-media-controls/controls/vision-media-controls.css"
    "${WEBCORE_DIR}/Modules/modern-media-controls/controls/vision-slider.css"
    "${WEBCORE_DIR}/Modules/modern-media-controls/controls/watchos-activity-indicator.css"
    "${WEBCORE_DIR}/Modules/modern-media-controls/controls/watchos-media-controls.css"
)

if (USE_THEME_ADWAITA)
    list(APPEND MODERN_MEDIA_CONTROLS_STYLE_SHEETS
        "${WEBCORE_DIR}/Modules/modern-media-controls/controls/adwaita-overrides.css"
    )
endif ()

add_custom_command(
    OUTPUT ${WebCore_DERIVED_SOURCES_DIR}/ModernMediaControls.css
    DEPENDS ${MODERN_MEDIA_CONTROLS_STYLE_SHEETS}
    COMMAND ${CMAKE_COMMAND} -E cat ${MODERN_MEDIA_CONTROLS_STYLE_SHEETS} > ${WebCore_DERIVED_SOURCES_DIR}/ModernMediaControls.css
    VERBATIM)

set(MODERN_MEDIA_CONTROLS_SCRIPTS
    "${WEBCORE_DIR}/Modules/modern-media-controls/main.js"
    "${WEBCORE_DIR}/Modules/modern-media-controls/gesture-recognizers/gesture-recognizer.js"
    "${WEBCORE_DIR}/Modules/modern-media-controls/gesture-recognizers/tap.js"
    "${WEBCORE_DIR}/Modules/modern-media-controls/gesture-recognizers/pinch.js"
    "${WEBCORE_DIR}/Modules/modern-media-controls/controls/scheduler.js"
    "${WEBCORE_DIR}/Modules/modern-media-controls/controls/layout-traits.js"
    "${WEBCORE_DIR}/Modules/modern-media-controls/controls/layout-node.js"
    "${WEBCORE_DIR}/Modules/modern-media-controls/controls/layout-item.js"
    "${WEBCORE_DIR}/Modules/modern-media-controls/controls/icon-service.js"
    "${WEBCORE_DIR}/Modules/modern-media-controls/controls/background-tint.js"
    "${WEBCORE_DIR}/Modules/modern-media-controls/controls/time-control.js"
    "${WEBCORE_DIR}/Modules/modern-media-controls/controls/time-label.js"
    "${WEBCORE_DIR}/Modules/modern-media-controls/controls/slider-base.js"
    "${WEBCORE_DIR}/Modules/modern-media-controls/controls/slider.js"
    "${WEBCORE_DIR}/Modules/modern-media-controls/controls/button.js"
    "${WEBCORE_DIR}/Modules/modern-media-controls/controls/play-pause-button.js"
    "${WEBCORE_DIR}/Modules/modern-media-controls/controls/skip-back-button.js"
    "${WEBCORE_DIR}/Modules/modern-media-controls/controls/skip-forward-button.js"
    "${WEBCORE_DIR}/Modules/modern-media-controls/controls/mute-button.js"
    "${WEBCORE_DIR}/Modules/modern-media-controls/controls/airplay-button.js"
    "${WEBCORE_DIR}/Modules/modern-media-controls/controls/pip-button.js"
    "${WEBCORE_DIR}/Modules/modern-media-controls/controls/tracks-button.js"
    "${WEBCORE_DIR}/Modules/modern-media-controls/controls/fullscreen-button.js"
    "${WEBCORE_DIR}/Modules/modern-media-controls/controls/seek-button.js"
    "${WEBCORE_DIR}/Modules/modern-media-controls/controls/rewind-button.js"
    "${WEBCORE_DIR}/Modules/modern-media-controls/controls/forward-button.js"
    "${WEBCORE_DIR}/Modules/modern-media-controls/controls/overflow-button.js"
    "${WEBCORE_DIR}/Modules/modern-media-controls/controls/close-button.js"
    "${WEBCORE_DIR}/Modules/modern-media-controls/controls/buttons-container.js"
    "${WEBCORE_DIR}/Modules/modern-media-controls/controls/status-label.js"
    "${WEBCORE_DIR}/Modules/modern-media-controls/controls/controls-bar.js"
    "${WEBCORE_DIR}/Modules/modern-media-controls/controls/auto-hide-controller.js"
    "${WEBCORE_DIR}/Modules/modern-media-controls/controls/media-controls.js"
    "${WEBCORE_DIR}/Modules/modern-media-controls/controls/background-click-delegate-notifier.js"
    "${WEBCORE_DIR}/Modules/modern-media-controls/controls/inline-media-controls.js"
    "${WEBCORE_DIR}/Modules/modern-media-controls/controls/ios-inline-media-controls.js"
    "${WEBCORE_DIR}/Modules/modern-media-controls/controls/ios-layout-traits.js"
    "${WEBCORE_DIR}/Modules/modern-media-controls/controls/macos-inline-media-controls.js"
    "${WEBCORE_DIR}/Modules/modern-media-controls/controls/macos-fullscreen-media-controls.js"
    "${WEBCORE_DIR}/Modules/modern-media-controls/controls/macos-layout-traits.js"
    "${WEBCORE_DIR}/Modules/modern-media-controls/controls/metadata-container.js"
    "${WEBCORE_DIR}/Modules/modern-media-controls/controls/placard.js"
    "${WEBCORE_DIR}/Modules/modern-media-controls/controls/airplay-placard.js"
    "${WEBCORE_DIR}/Modules/modern-media-controls/controls/invalid-placard.js"
    "${WEBCORE_DIR}/Modules/modern-media-controls/controls/pip-placard.js"
    "${WEBCORE_DIR}/Modules/modern-media-controls/controls/fullscreen-placard.js"
    "${WEBCORE_DIR}/Modules/modern-media-controls/controls/tvos-layout-traits.js"
    "${WEBCORE_DIR}/Modules/modern-media-controls/controls/tvos-media-controls.js"
    "${WEBCORE_DIR}/Modules/modern-media-controls/controls/vision-slider.js"
    "${WEBCORE_DIR}/Modules/modern-media-controls/controls/vision-volume-container.js"
    "${WEBCORE_DIR}/Modules/modern-media-controls/controls/vision-media-controls.js"
    "${WEBCORE_DIR}/Modules/modern-media-controls/controls/vision-layout-traits.js"
    "${WEBCORE_DIR}/Modules/modern-media-controls/controls/watchos-activity-indicator.js"
    "${WEBCORE_DIR}/Modules/modern-media-controls/controls/watchos-media-controls.js"
    "${WEBCORE_DIR}/Modules/modern-media-controls/controls/watchos-layout-traits.js"
)

if (USE_THEME_ADWAITA)
    list(APPEND MODERN_MEDIA_CONTROLS_SCRIPTS
        "${WEBCORE_DIR}/Modules/modern-media-controls/controls/adwaita-inline-media-controls.js"
        "${WEBCORE_DIR}/Modules/modern-media-controls/controls/adwaita-fullscreen-media-controls.js"
        "${WEBCORE_DIR}/Modules/modern-media-controls/controls/adwaita-layout-traits.js"
    )
endif ()

list(APPEND MODERN_MEDIA_CONTROLS_SCRIPTS
    "${WEBCORE_DIR}/Modules/modern-media-controls/media/media-controller-support.js"
    "${WEBCORE_DIR}/Modules/modern-media-controls/media/airplay-support.js"
    "${WEBCORE_DIR}/Modules/modern-media-controls/media/audio-support.js"
    "${WEBCORE_DIR}/Modules/modern-media-controls/media/close-support.js"
    "${WEBCORE_DIR}/Modules/modern-media-controls/media/controls-visibility-support.js"
    "${WEBCORE_DIR}/Modules/modern-media-controls/media/fullscreen-support.js"
    "${WEBCORE_DIR}/Modules/modern-media-controls/media/metadata-support.js"
    "${WEBCORE_DIR}/Modules/modern-media-controls/media/mute-support.js"
    "${WEBCORE_DIR}/Modules/modern-media-controls/media/overflow-support.js"
    "${WEBCORE_DIR}/Modules/modern-media-controls/media/pip-support.js"
    "${WEBCORE_DIR}/Modules/modern-media-controls/media/placard-support.js"
    "${WEBCORE_DIR}/Modules/modern-media-controls/media/playback-support.js"
    "${WEBCORE_DIR}/Modules/modern-media-controls/media/scrubbing-support.js"
    "${WEBCORE_DIR}/Modules/modern-media-controls/media/seek-support.js"
    "${WEBCORE_DIR}/Modules/modern-media-controls/media/seek-backward-support.js"
    "${WEBCORE_DIR}/Modules/modern-media-controls/media/seek-forward-support.js"
    "${WEBCORE_DIR}/Modules/modern-media-controls/media/skip-back-support.js"
    "${WEBCORE_DIR}/Modules/modern-media-controls/media/skip-forward-support.js"
    "${WEBCORE_DIR}/Modules/modern-media-controls/media/spatial-video-support.js"
    "${WEBCORE_DIR}/Modules/modern-media-controls/media/start-support.js"
    "${WEBCORE_DIR}/Modules/modern-media-controls/media/status-support.js"
    "${WEBCORE_DIR}/Modules/modern-media-controls/media/time-control-support.js"
    "${WEBCORE_DIR}/Modules/modern-media-controls/media/tracks-support.js"
    "${WEBCORE_DIR}/Modules/modern-media-controls/media/volume-support.js"
    "${WEBCORE_DIR}/Modules/modern-media-controls/media/media-document-controller.js"
    "${WEBCORE_DIR}/Modules/modern-media-controls/media/watchos-media-controls-support.js"
    "${WEBCORE_DIR}/Modules/modern-media-controls/media/media-controller.js"
)

add_custom_command(
    OUTPUT ${WebCore_DERIVED_SOURCES_DIR}/ModernMediaControls.js
    DEPENDS ${MODERN_MEDIA_CONTROLS_SCRIPTS}
    COMMAND ${CMAKE_COMMAND} -E cat ${MODERN_MEDIA_CONTROLS_SCRIPTS} > ${WebCore_DERIVED_SOURCES_DIR}/ModernMediaControls.js
    VERBATIM)

# Generate process sync data files
add_custom_command(
    OUTPUT ${WebCore_DERIVED_SOURCES_DIR}/DocumentSyncData.cpp ${WebCore_DERIVED_SOURCES_DIR}/DocumentSyncData.h ${WebCore_DERIVED_SOURCES_DIR}/DocumentSyncClient.cpp ${WebCore_DERIVED_SOURCES_DIR}/DocumentSyncClient.h ${WebCore_DERIVED_SOURCES_DIR}/DocumentSyncData.serialization.in
    MAIN_DEPENDENCY ${WEBCORE_DIR}/page/DocumentSyncData.in
    DEPENDS ${WEBCORE_DIR}/Scripts/generate-process-sync-data.py
    COMMAND ${PYTHON_EXECUTABLE} ${WEBCORE_DIR}/Scripts/generate-process-sync-data.py "Document" ${WEBCORE_DIR}/page/DocumentSyncData.in ${WebCore_DERIVED_SOURCES_DIR}
    VERBATIM)
list(APPEND WebCore_SOURCES ${WebCore_DERIVED_SOURCES_DIR}/DocumentSyncData.cpp)
list(APPEND WebCore_SOURCES ${WebCore_DERIVED_SOURCES_DIR}/DocumentSyncData.h)
list(APPEND WebCore_SOURCES ${WebCore_DERIVED_SOURCES_DIR}/DocumentSyncClient.cpp)
list(APPEND WebCore_SOURCES ${WebCore_DERIVED_SOURCES_DIR}/DocumentSyncClient.h)

add_custom_command(
    OUTPUT ${WebCore_DERIVED_SOURCES_DIR}/FrameTreeSyncData.cpp ${WebCore_DERIVED_SOURCES_DIR}/FrameTreeSyncData.h ${WebCore_DERIVED_SOURCES_DIR}/FrameTreeSyncClient.cpp ${WebCore_DERIVED_SOURCES_DIR}/FrameTreeSyncClient.h ${WebCore_DERIVED_SOURCES_DIR}/FrameTreeSyncData.serialization.in
    MAIN_DEPENDENCY ${WEBCORE_DIR}/page/FrameTreeSyncData.in
    DEPENDS ${WEBCORE_DIR}/Scripts/generate-process-sync-data.py
    COMMAND ${PYTHON_EXECUTABLE} ${WEBCORE_DIR}/Scripts/generate-process-sync-data.py "FrameTree" ${WEBCORE_DIR}/page/FrameTreeSyncData.in ${WebCore_DERIVED_SOURCES_DIR}
    VERBATIM)
list(APPEND WebCore_SOURCES ${WebCore_DERIVED_SOURCES_DIR}/FrameTreeSyncData.cpp)
list(APPEND WebCore_SOURCES ${WebCore_DERIVED_SOURCES_DIR}/FrameTreeSyncData.h)
list(APPEND WebCore_SOURCES ${WebCore_DERIVED_SOURCES_DIR}/FrameTreeSyncClient.cpp)
list(APPEND WebCore_SOURCES ${WebCore_DERIVED_SOURCES_DIR}/FrameTreeSyncClient.h)


# Modules that the bindings generator scripts may use
set(SCRIPTS_RESOLVE_SUPPLEMENTAL
    ${WEBCORE_DIR}/bindings/scripts/IDLParser.pm
)
set(SCRIPTS_BINDINGS
    ${WEBCORE_DIR}/bindings/scripts/CodeGenerator.pm
    ${WEBCORE_DIR}/bindings/scripts/CodeGeneratorJS.pm
    ${WEBCORE_DIR}/bindings/scripts/Hasher.pm
    ${WEBCORE_DIR}/bindings/scripts/IDLParser.pm
    ${WEBCORE_DIR}/bindings/scripts/InFilesParser.pm
    ${WEBCORE_DIR}/bindings/scripts/StaticString.pm
    ${WEBCORE_DIR}/bindings/scripts/preprocessor.pm
)

set(SUPPLEMENTAL_DEPENDENCY_FILE ${WebCore_DERIVED_SOURCES_DIR}/supplemental_dependency.tmp)
set(ISO_SUBSPACES_HEADER_FILE ${WebCore_DERIVED_SOURCES_DIR}/DOMIsoSubspaces.h)
set(CLIENT_ISO_SUBSPACES_HEADER_FILE ${WebCore_DERIVED_SOURCES_DIR}/DOMClientIsoSubspaces.h)
set(CONSTRUCTORS_HEADER_FILE ${WebCore_DERIVED_SOURCES_DIR}/DOMConstructors.h)
set(WINDOW_CONSTRUCTORS_FILE ${WebCore_DERIVED_SOURCES_DIR}/DOMWindowConstructors.idl)
set(WORKERGLOBALSCOPE_CONSTRUCTORS_FILE ${WebCore_DERIVED_SOURCES_DIR}/WorkerGlobalScopeConstructors.idl)
set(DEDICATEDWORKERGLOBALSCOPE_CONSTRUCTORS_FILE ${WebCore_DERIVED_SOURCES_DIR}/DedicatedWorkerGlobalScopeConstructors.idl)
set(SERVICEWORKERGLOBALSCOPE_CONSTRUCTORS_FILE ${WebCore_DERIVED_SOURCES_DIR}/ServiceWorkerGlobalScopeConstructors.idl)
set(SHAREDWORKERGLOBALSCOPE_CONSTRUCTORS_FILE ${WebCore_DERIVED_SOURCES_DIR}/SharedWorkerGlobalScopeConstructors.idl)
set(WORKLETGLOBALSCOPE_CONSTRUCTORS_FILE ${WebCore_DERIVED_SOURCES_DIR}/WorkletGlobalScopeConstructors.idl)
set(PAINTWORKLETGLOBALSCOPE_CONSTRUCTORS_FILE ${WebCore_DERIVED_SOURCES_DIR}/PaintWorkletGlobalScopeConstructors.idl)
set(AUDIOWORKLETGLOBALSCOPE_CONSTRUCTORS_FILE ${WebCore_DERIVED_SOURCES_DIR}/AudioWorkletGlobalScopeConstructors.idl)

set(WebCore_INTERFACE_LIBRARIES WebCore)
if (NOT USE_FRAMEWORK_BUNDLES)
    set(WebCore_INTERFACE_INCLUDE_DIRECTORIES ${WebCore_PRIVATE_FRAMEWORK_HEADERS_DIR})
endif ()

if (NOT APPLE OR NOT ENABLE_WEBGPU)
    # The WebGPU C++ API header, <WebGPU/WebGPUCpp.h>, which builds without WebGPU.framework copy to
    # a plain include directory. WebCore headers include it, so the users of WebCore need it too.
    list(APPEND WebCore_PRIVATE_INCLUDE_DIRECTORIES ${WebGPU_PRIVATE_FRAMEWORK_HEADERS_DIR})
    list(APPEND WebCore_INTERFACE_INCLUDE_DIRECTORIES ${WebGPU_PRIVATE_FRAMEWORK_HEADERS_DIR})
    list(APPEND WebCore_DEPENDENCIES WebGPU_CopyCppAPIHeaders)
    list(APPEND WebCore_INTERFACE_DEPENDENCIES WebGPU_CopyCppAPIHeaders)
endif ()

set(WebCoreTestSupport_INTERFACE_LIBRARIES WebCoreTestSupport)
set(WebCoreTestSupport_INTERFACE_INCLUDE_DIRECTORIES
    ${WebCore_PRIVATE_FRAMEWORK_HEADERS_DIR}/WebCoreTestSupport
)

if (ENABLE_LAYOUT_TESTS OR ENABLE_API_TESTS)
    set(ENABLE_WEBCORE_TEST_SUPPORT ON)
else ()
    set(ENABLE_WEBCORE_TEST_SUPPORT OFF)
endif ()

WEBKIT_FRAMEWORK_DECLARE(WebCore)
if (ENABLE_WEBCORE_TEST_SUPPORT)
    WEBKIT_LIBRARY_DECLARE(WebCoreTestSupport)
endif ()
WEBKIT_INCLUDE_CONFIG_FILES_IF_EXISTS()
WEBKIT_ADD_TARGET_UNSAFE_BUFFER_WARNINGS(WebCore)
if (ENABLE_WEBCORE_TEST_SUPPORT)
    WEBKIT_ADD_TARGET_UNSAFE_BUFFER_WARNINGS(WebCoreTestSupport)
endif ()

if (ENABLE_MALLOC_HEAP_BREAKDOWN)
    list(APPEND WebCore_LIBRARIES ${MALLOC_HEAP_BREAKDOWN_LIBRARIES})
endif ()

list(APPEND WebCoreTestSupport_LIBRARIES ${WebCore_LIBRARIES})
list(APPEND WebCoreTestSupport_PRIVATE_LIBRARIES ${WebCore_PRIVATE_LIBRARIES})
list(APPEND WebCoreTestSupport_DEPENDENCIES WebCore)

MAKE_HASH_TOOLS(${WEBCORE_DIR}/platform/ColorData)
list(APPEND WebCore_SOURCES ${WebCore_DERIVED_SOURCES_DIR}/ColorData.cpp)

# Generate DOMJITAbstractHeapRepository.h
add_custom_command(
    OUTPUT ${WebCore_DERIVED_SOURCES_DIR}/DOMJITAbstractHeapRepository.h
    MAIN_DEPENDENCY ${WEBCORE_DIR}/domjit/DOMJITAbstractHeapRepository.yaml
    DEPENDS ${WEBCORE_DIR}/domjit/generate-abstract-heap.rb
    COMMAND ${Ruby_EXECUTABLE} ${WEBCORE_DIR}/domjit/generate-abstract-heap.rb ${WEBCORE_DIR}/domjit/DOMJITAbstractHeapRepository.yaml ${WebCore_DERIVED_SOURCES_DIR}/DOMJITAbstractHeapRepository.h
    VERBATIM)
list(APPEND WebCore_SOURCES ${WebCore_DERIVED_SOURCES_DIR}/DOMJITAbstractHeapRepository.h)

# Generate XMLViewerCSS.h
add_custom_command(
    OUTPUT ${WebCore_DERIVED_SOURCES_DIR}/XMLViewerCSS.h ${WebCore_DERIVED_SOURCES_DIR}/XMLViewer.min.css
    MAIN_DEPENDENCY ${WEBCORE_DIR}/xml/XMLViewer.css
    DEPENDS ${JavaScriptCore_SCRIPTS_DIR}/xxd.pl ${JavaScriptCore_SCRIPTS_DIR}/cssmin.py
    COMMAND ${PYTHON_EXECUTABLE} ${JavaScriptCore_SCRIPTS_DIR}/cssmin.py < ${WEBCORE_DIR}/xml/XMLViewer.css > ${WebCore_DERIVED_SOURCES_DIR}/XMLViewer.min.css
    COMMAND ${PERL_EXECUTABLE} ${JavaScriptCore_SCRIPTS_DIR}/xxd.pl XMLViewer_css ${WebCore_DERIVED_SOURCES_DIR}/XMLViewer.min.css ${WebCore_DERIVED_SOURCES_DIR}/XMLViewerCSS.h
    VERBATIM)
list(APPEND WebCore_SOURCES ${WebCore_DERIVED_SOURCES_DIR}/XMLViewerCSS.h)

# Generate XMLViewerJS.h
add_custom_command(
    OUTPUT ${WebCore_DERIVED_SOURCES_DIR}/XMLViewerJS.h ${WebCore_DERIVED_SOURCES_DIR}/XMLViewer.min.js
    MAIN_DEPENDENCY ${WEBCORE_DIR}/xml/XMLViewer.js
    DEPENDS ${JavaScriptCore_SCRIPTS_DIR}/xxd.pl ${JavaScriptCore_SCRIPTS_DIR}/jsmin.py
    COMMAND ${PYTHON_EXECUTABLE} ${JavaScriptCore_SCRIPTS_DIR}/jsmin.py < ${WEBCORE_DIR}/xml/XMLViewer.js > ${WebCore_DERIVED_SOURCES_DIR}/XMLViewer.min.js
    COMMAND ${PERL_EXECUTABLE} ${JavaScriptCore_SCRIPTS_DIR}/xxd.pl XMLViewer_js ${WebCore_DERIVED_SOURCES_DIR}/XMLViewer.min.js ${WebCore_DERIVED_SOURCES_DIR}/XMLViewerJS.h
    VERBATIM)
list(APPEND WebCore_SOURCES ${WebCore_DERIVED_SOURCES_DIR}/XMLViewerJS.h)

# Generate HTML entity table
add_custom_command(
    OUTPUT ${WebCore_DERIVED_SOURCES_DIR}/HTMLEntityTable.cpp
    MAIN_DEPENDENCY ${WEBCORE_DIR}/html/parser/HTMLEntityNames.in
    DEPENDS ${WEBCORE_DIR}/html/parser/create-html-entity-table
    COMMAND ${PYTHON_EXECUTABLE} ${WEBCORE_DIR}/html/parser/create-html-entity-table -o ${WebCore_DERIVED_SOURCES_DIR}/HTMLEntityTable.cpp ${WEBCORE_DIR}/html/parser/HTMLEntityNames.in
    VERBATIM)
list(APPEND WebCore_SOURCES ${WebCore_DERIVED_SOURCES_DIR}/HTMLEntityTable.cpp)

# Generate HTTP header names
add_custom_command(
    OUTPUT ${WebCore_DERIVED_SOURCES_DIR}/HTTPHeaderNames.cpp ${WebCore_DERIVED_SOURCES_DIR}/HTTPHeaderNames.gperf ${WebCore_DERIVED_SOURCES_DIR}/HTTPHeaderNames.h ${WebCore_DERIVED_SOURCES_DIR}/HTTPHeaderNames.serialization.in
    MAIN_DEPENDENCY ${WEBCORE_DIR}/platform/network/HTTPHeaderNames.in
    DEPENDS ${WEBCORE_DIR}/platform/network/create-http-header-name-table
    WORKING_DIRECTORY ${WebCore_DERIVED_SOURCES_DIR}
    COMMAND ${PYTHON_EXECUTABLE} ${WEBCORE_DIR}/platform/network/create-http-header-name-table ${WEBCORE_DIR}/platform/network/HTTPHeaderNames.in "${GPERF_EXECUTABLE}"
    VERBATIM)
list(APPEND WebCore_SOURCES ${WebCore_DERIVED_SOURCES_DIR}/HTTPHeaderNames.cpp)

# Log messages
add_custom_command(
    OUTPUT ${WebCore_DERIVED_SOURCES_DIR}/WebCoreLogDefinitions.h ${WebCore_DERIVED_SOURCES_DIR}/WebCoreVirtualLogFunctions.h
    MAIN_DEPENDENCY ${WEBCORE_DIR}/platform/LogMessages.in
    DEPENDS ${WEBCORE_DIR}/Scripts/generate-log-declarations.py
    WORKING_DIRECTORY ${WebCore_DERIVED_SOURCES_DIR}
    COMMAND ${PYTHON_EXECUTABLE} ${WEBCORE_DIR}/Scripts/generate-log-declarations.py ${WEBCORE_DIR}/platform/LogMessages.in ${WebCore_DERIVED_SOURCES_DIR}/WebCoreLogDefinitions.h ${WebCore_DERIVED_SOURCES_DIR}/WebCoreVirtualLogFunctions.h
    VERBATIM)
list(APPEND WebCore_SOURCES ${WebCore_DERIVED_SOURCES_DIR}/WebCoreLogDefinitions.h)

# The generators never include Platform.h, so pass its feature defines through
# --defines-file.
set(_platform_defines_file_arg)
set(_platform_defines_file_dep)
if (WEBKIT_PLATFORM_FEATURE_DEFINES_FILE)
    set(_platform_defines_file_arg --defines-file "${WEBKIT_PLATFORM_FEATURE_DEFINES_FILE}")
    set(_platform_defines_file_dep "${WEBKIT_PLATFORM_FEATURE_DEFINES_FILE}")
endif ()

# Generate CSS property names
add_custom_command(
    OUTPUT ${WebCore_DERIVED_SOURCES_DIR}/CSSProperties.json ${WebCore_DERIVED_SOURCES_DIR}/CSSPropertyInitialValuesGeneratedInlines.h ${WebCore_DERIVED_SOURCES_DIR}/CSSPropertyNames.h ${WebCore_DERIVED_SOURCES_DIR}/CSSPropertyNames.cpp ${WebCore_DERIVED_SOURCES_DIR}/CSSPropertyNames.gperf ${WebCore_DERIVED_SOURCES_DIR}/CSSPropertyParsing.h ${WebCore_DERIVED_SOURCES_DIR}/CSSPropertyParsing.cpp ${WebCore_DERIVED_SOURCES_DIR}/CSSPropertyParsingSwift.swift ${WebCore_DERIVED_SOURCES_DIR}/StyleBuilderGenerated.cpp ${WebCore_DERIVED_SOURCES_DIR}/StyleChangedAnimatablePropertiesGenerated.cpp ${WebCore_DERIVED_SOURCES_DIR}/StyleComputedStyleProperties.h ${WebCore_DERIVED_SOURCES_DIR}/StyleComputedStyleProperties.cpp ${WebCore_DERIVED_SOURCES_DIR}/StyleComputedStyleProperties+ConstructionInlines.h ${WebCore_DERIVED_SOURCES_DIR}/StyleComputedStyleProperties+GettersInlines.h ${WebCore_DERIVED_SOURCES_DIR}/StyleComputedStyleProperties+InitialInlines.h ${WebCore_DERIVED_SOURCES_DIR}/StyleComputedStyleProperties+SettersInlines.h ${WebCore_DERIVED_SOURCES_DIR}/StyleExtractorGenerated.cpp ${WebCore_DERIVED_SOURCES_DIR}/StyleInterpolationWrapperMap.h ${WebCore_DERIVED_SOURCES_DIR}/StyleInterpolationWrapperMap.cpp ${WebCore_DERIVED_SOURCES_DIR}/StylePropertyShorthandFunctions.h ${WebCore_DERIVED_SOURCES_DIR}/StylePropertyShorthandFunctions.cpp ${WebCore_DERIVED_SOURCES_DIR}/UsedStyleProperties.h ${WebCore_DERIVED_SOURCES_DIR}/UsedStyleProperties.cpp ${WebCore_DERIVED_SOURCES_DIR}/CSSStyleProperties+PropertyNames.idl
    MAIN_DEPENDENCY ${WEBCORE_DIR}/css/scripts/process-css-properties.py
    DEPENDS ${WebCore_CSS_PROPERTY_NAMES} ${_platform_defines_file_dep}
    WORKING_DIRECTORY ${WebCore_DERIVED_SOURCES_DIR}
    COMMAND ${PERL_EXECUTABLE} -ne "print" ${WebCore_CSS_PROPERTY_NAMES} > ${WebCore_DERIVED_SOURCES_DIR}/CSSProperties.json
    COMMAND ${PYTHON_EXECUTABLE} ${WEBCORE_DIR}/css/scripts/process-css-properties.py --defines "${FEATURE_DEFINES_WITH_SPACE_SEPARATOR} ${CSS_VALUE_PLATFORM_DEFINES}" ${_platform_defines_file_arg} --gperf-executable "${GPERF_EXECUTABLE}"
    VERBATIM)
list(APPEND WebCore_SOURCES ${WebCore_DERIVED_SOURCES_DIR}/CSSPropertyNames.cpp)
list(APPEND WebCore_SOURCES ${WebCore_DERIVED_SOURCES_DIR}/CSSPropertyParsing.cpp)
list(APPEND WebCore_SOURCES ${WebCore_DERIVED_SOURCES_DIR}/StyleBuilderGenerated.cpp)
list(APPEND WebCore_SOURCES ${WebCore_DERIVED_SOURCES_DIR}/StyleChangedAnimatablePropertiesGenerated.cpp)
list(APPEND WebCore_SOURCES ${WebCore_DERIVED_SOURCES_DIR}/StyleComputedStyleProperties.cpp)
list(APPEND WebCore_SOURCES ${WebCore_DERIVED_SOURCES_DIR}/StyleExtractorGenerated.cpp)
list(APPEND WebCore_SOURCES ${WebCore_DERIVED_SOURCES_DIR}/StyleInterpolationWrapperMap.cpp)
list(APPEND WebCore_SOURCES ${WebCore_DERIVED_SOURCES_DIR}/StylePropertyShorthandFunctions.cpp)
list(APPEND WebCore_SOURCES ${WebCore_DERIVED_SOURCES_DIR}/UsedStyleProperties.cpp)
list(APPEND WebCore_SUPPLEMENTAL_IDL_FILES ${WebCore_DERIVED_SOURCES_DIR}/CSSStyleProperties+PropertyNames.idl)

# Generate CSS value keywords
add_custom_command(
    OUTPUT ${WebCore_DERIVED_SOURCES_DIR}/CSSValueKeywords.in ${WebCore_DERIVED_SOURCES_DIR}/CSSValueKeywords.h ${WebCore_DERIVED_SOURCES_DIR}/CSSValueKeywords.cpp ${WebCore_DERIVED_SOURCES_DIR}/CSSValueKeywords.gperf ${WebCore_DERIVED_SOURCES_DIR}/CSSValueKeywords.serialization.in
    MAIN_DEPENDENCY ${WEBCORE_DIR}/css/scripts/process-css-values.py
    DEPENDS ${WebCore_CSS_VALUE_KEYWORDS} ${_platform_defines_file_dep}
    WORKING_DIRECTORY ${WebCore_DERIVED_SOURCES_DIR}
    COMMAND ${PERL_EXECUTABLE} -ne "print" ${WebCore_CSS_VALUE_KEYWORDS} > ${WebCore_DERIVED_SOURCES_DIR}/CSSValueKeywords.in
    COMMAND ${PYTHON_EXECUTABLE} ${WEBCORE_DIR}/css/scripts/process-css-values.py --defines "${FEATURE_DEFINES_WITH_SPACE_SEPARATOR} ${CSS_VALUE_PLATFORM_DEFINES}" ${_platform_defines_file_arg} --gperf-executable "${GPERF_EXECUTABLE}"
    VERBATIM)
list(APPEND WebCore_SOURCES ${WebCore_DERIVED_SOURCES_DIR}/CSSValueKeywords.cpp)

# Generate code and maps for CSS pseudo class & element selectors.
add_custom_command(
    OUTPUT ${WebCore_DERIVED_SOURCES_DIR}/CSSSelectorEnums.h ${WebCore_DERIVED_SOURCES_DIR}/CSSSelectorInlines.h ${WebCore_DERIVED_SOURCES_DIR}/SelectorPseudoClassAndCompatibilityElementMap.gperf ${WebCore_DERIVED_SOURCES_DIR}/SelectorPseudoClassAndCompatibilityElementMap.cpp ${WebCore_DERIVED_SOURCES_DIR}/SelectorPseudoElementMap.gperf ${WebCore_DERIVED_SOURCES_DIR}/SelectorPseudoElementMap.cpp ${WebCore_DERIVED_SOURCES_DIR}/UserAgentParts.cpp ${WebCore_DERIVED_SOURCES_DIR}/UserAgentParts.h
    MAIN_DEPENDENCY ${WEBCORE_DIR}/css/scripts/process-css-pseudo-selectors.py
    DEPENDS ${WebCore_CSS_PSEUDO_SELECTORS} ${_platform_defines_file_dep}
    WORKING_DIRECTORY ${WebCore_DERIVED_SOURCES_DIR}
    COMMAND ${PERL_EXECUTABLE} -ne "print" ${WebCore_CSS_PSEUDO_SELECTORS} > ${WebCore_DERIVED_SOURCES_DIR}/CSSPseudoSelectors.json
    COMMAND ${PYTHON_EXECUTABLE} ${WEBCORE_DIR}/css/scripts/process-css-pseudo-selectors.py --defines "${FEATURE_DEFINES_WITH_SPACE_SEPARATOR}" ${_platform_defines_file_arg} --gperf-executable "${GPERF_EXECUTABLE}"
    VERBATIM)
list(APPEND WebCore_SOURCES ${WebCore_DERIVED_SOURCES_DIR}/SelectorPseudoClassAndCompatibilityElementMap.cpp)
list(APPEND WebCore_SOURCES ${WebCore_DERIVED_SOURCES_DIR}/SelectorPseudoElementMap.cpp)
list(APPEND WebCore_SOURCES ${WebCore_DERIVED_SOURCES_DIR}/UserAgentParts.cpp)
list(APPEND WebCore_SOURCES ${WebCore_DERIVED_SOURCES_DIR}/UserAgentParts.h)

# Generate user agent styles
add_custom_command(
    OUTPUT ${WebCore_DERIVED_SOURCES_DIR}/UserAgentStyleSheetsData.cpp ${WebCore_DERIVED_SOURCES_DIR}/UserAgentStyleSheets.h
    MAIN_DEPENDENCY ${WEBCORE_DIR}/css/make-css-file-arrays.pl
    DEPENDS ${WebCore_USER_AGENT_STYLE_SHEETS} ${WEBCORE_DIR}/bindings/scripts/preprocessor.pm ${_platform_defines_file_dep}
    COMMAND ${PERL_EXECUTABLE} ${WEBCORE_DIR}/css/make-css-file-arrays.pl --defines "${FEATURE_DEFINES_WITH_SPACE_SEPARATOR}" ${_platform_defines_file_arg} ${WebCore_DERIVED_SOURCES_DIR}/UserAgentStyleSheets.h ${WebCore_DERIVED_SOURCES_DIR}/UserAgentStyleSheetsData.cpp ${WebCore_USER_AGENT_STYLE_SHEETS}
    VERBATIM)
list(APPEND WebCore_SOURCES ${WebCore_DERIVED_SOURCES_DIR}/UserAgentStyleSheetsData.cpp)

if (WebCore_USER_AGENT_SCRIPTS)
    # Necessary variables:
    # WebCore_USER_AGENT_SCRIPTS containing the JavaScript sources list
    # WebCore_USER_AGENT_SCRIPTS_DEPENDENCIES containing the source file that will load the scripts to add the proper
    #   dependency and having them built at the right moment

    MAKE_JS_FILE_ARRAYS(
        ${WebCore_DERIVED_SOURCES_DIR}/UserAgentScriptsData.cpp
        ${WebCore_DERIVED_SOURCES_DIR}/UserAgentScripts.h
        WebCore
        WebCore_USER_AGENT_SCRIPTS
        WebCore_USER_AGENT_SCRIPTS_DEPENDENCIES
    )
    list(APPEND WebCore_SOURCES ${WebCore_DERIVED_SOURCES_DIR}/UserAgentScriptsData.cpp)
endif ()

set(FEATURE_DEFINES_JAVASCRIPT "LANGUAGE_JAVASCRIPT ${FEATURE_DEFINES_WITH_SPACE_SEPARATOR}")

set(SETTINGS_TEMPLATES
    ${WEBCORE_DIR}/Scripts/SettingsTemplates/InternalSettingsGenerated.cpp.erb
    ${WEBCORE_DIR}/Scripts/SettingsTemplates/InternalSettingsGenerated.idl.erb
    ${WEBCORE_DIR}/Scripts/SettingsTemplates/InternalSettingsGenerated.h.erb
    ${WEBCORE_DIR}/Scripts/SettingsTemplates/Settings.cpp.erb
    ${WEBCORE_DIR}/Scripts/SettingsTemplates/Settings.h.erb)
set(WTF_WEB_PREFERENCES ${WTF_SCRIPTS_DIR}/Preferences/UnifiedWebPreferences.yaml ${WEB_PREFERENCES_ADDITIONS})
set_source_files_properties(${WTF_WEB_PREFERENCES} PROPERTIES GENERATED TRUE)
add_custom_command(
    OUTPUT ${WebCore_DERIVED_SOURCES_DIR}/Settings.h
       ${WebCore_DERIVED_SOURCES_DIR}/Settings.cpp
       ${WebCore_DERIVED_SOURCES_DIR}/InternalSettingsGenerated.h
       ${WebCore_DERIVED_SOURCES_DIR}/InternalSettingsGenerated.cpp
       ${WebCore_DERIVED_SOURCES_DIR}/InternalSettingsGenerated.idl
    MAIN_DEPENDENCY ${WEBCORE_DIR}/page/Settings.yaml
    DEPENDS ${WEBCORE_DIR}/Scripts/GenerateSettings.rb ${SETTINGS_TEMPLATES} WTF_CopyPreferences ${WTF_WEB_PREFERENCES} ${WEBKITADDITIONS_HEADERS_DEPENDENCIES}
    COMMAND ${Ruby_EXECUTABLE} ${WEBCORE_DIR}/Scripts/GenerateSettings.rb --outputDir ${WebCore_DERIVED_SOURCES_DIR} --template "$<JOIN:${SETTINGS_TEMPLATES},;--template;>" ${WTF_WEB_PREFERENCES} ${WEBCORE_DIR}/page/Settings.yaml
    COMMAND_EXPAND_LISTS
    VERBATIM)
list(APPEND WebCore_SOURCES ${WebCore_DERIVED_SOURCES_DIR}/Settings.h)
list(APPEND WebCore_SOURCES ${WebCore_DERIVED_SOURCES_DIR}/Settings.cpp)
list(APPEND WebCoreTestSupport_SOURCES ${WebCore_DERIVED_SOURCES_DIR}/InternalSettingsGenerated.cpp)
list(APPEND WebCoreTestSupport_IDL_FILES ${WebCore_DERIVED_SOURCES_DIR}/InternalSettingsGenerated.idl)

set(QUIRK_BEHAVIORS_TEMPLATES
    ${WEBCORE_DIR}/Scripts/QuirkBehaviorsTemplates/QuirkBehaviorDeclarations.cpp.erb
    ${WEBCORE_DIR}/Scripts/QuirkBehaviorsTemplates/QuirkBehaviorDeclarations.h.erb
    ${WEBCORE_DIR}/Scripts/QuirkBehaviorsTemplates/QuirkBehaviorID.h.erb
    ${WEBCORE_DIR}/Scripts/QuirkBehaviorsTemplates/QuirkBehaviorID.serialization.in.erb
    ${WEBCORE_DIR}/Scripts/QuirkBehaviorsTemplates/QuirksAccessors.cpp.erb
    ${WEBCORE_DIR}/Scripts/QuirkBehaviorsTemplates/QuirksAccessors.h.erb)
add_custom_command(
    OUTPUT ${WebCore_DERIVED_SOURCES_DIR}/QuirkBehaviorDeclarations.cpp
       ${WebCore_DERIVED_SOURCES_DIR}/QuirkBehaviorDeclarations.h
       ${WebCore_DERIVED_SOURCES_DIR}/QuirkBehaviorID.h
       ${WebCore_DERIVED_SOURCES_DIR}/QuirkBehaviorID.serialization.in
       ${WebCore_DERIVED_SOURCES_DIR}/QuirksAccessors.cpp
       ${WebCore_DERIVED_SOURCES_DIR}/QuirksAccessors.h
    MAIN_DEPENDENCY ${WEBCORE_DIR}/page/QuirkBehaviors.yaml
    DEPENDS ${WEBCORE_DIR}/page/QuirkBuildConditions.yaml ${WEBCORE_DIR}/Scripts/GenerateQuirkBehaviors.rb ${QUIRK_BEHAVIORS_TEMPLATES}
    COMMAND ${Ruby_EXECUTABLE} ${WEBCORE_DIR}/Scripts/GenerateQuirkBehaviors.rb --outputDir ${WebCore_DERIVED_SOURCES_DIR} --template "$<JOIN:${QUIRK_BEHAVIORS_TEMPLATES},;--template;>" ${WEBCORE_DIR}/page/QuirkBehaviors.yaml ${WEBCORE_DIR}/page/QuirkBuildConditions.yaml
    COMMAND_EXPAND_LISTS
    VERBATIM)
list(APPEND WebCore_SOURCES ${WebCore_DERIVED_SOURCES_DIR}/QuirkBehaviorDeclarations.h)
list(APPEND WebCore_SOURCES ${WebCore_DERIVED_SOURCES_DIR}/QuirkBehaviorID.h)
list(APPEND WebCore_SOURCES ${WebCore_DERIVED_SOURCES_DIR}/QuirksAccessors.h)

set(WebCore_BINDINGS_PP_INPUT_FILES ${WebCore_IDL_FILES} ${WebCore_SUPPLEMENTAL_IDL_FILES})
if (ENABLE_WEBCORE_TEST_SUPPORT)
    list(APPEND WebCore_BINDINGS_PP_INPUT_FILES ${WebCoreTestSupport_IDL_FILES})
endif ()

GENERATE_BINDINGS(WebCoreBindings
    OUTPUT_SOURCE WebCore_SOURCES
    INPUT_FILES ${WebCore_IDL_FILES}
    SUPPLEMENTAL_IDL_FILES ${WebCore_SUPPLEMENTAL_IDL_FILES}
    PP_INPUT_FILES ${WebCore_BINDINGS_PP_INPUT_FILES}
    BASE_DIR ${WEBCORE_DIR}
    FEATURES ${FEATURE_DEFINES_JAVASCRIPT}
    DESTINATION ${WebCore_DERIVED_SOURCES_DIR}
    GENERATOR JS
    SUPPLEMENTAL_DEPFILE ${SUPPLEMENTAL_DEPENDENCY_FILE}
    INSPECTOR_NATIVE_FUNCTION_PARAMETERS_FILE ${WebCore_DERIVED_SOURCES_DIR}/InspectorNativeFunctionParameters.json
    # Auxiliary translation unit emitted alongside JSDOMWindow.cpp by
    # CodeGeneratorJS.pm to keep JSDOMWindow.cpp's compile time off the build's
    # critical path.
    EXTRA_OUTPUT ${WebCore_DERIVED_SOURCES_DIR}/JSDOMWindowConstructorAttributes.cpp
    PP_EXTRA_OUTPUT
    ${ISO_SUBSPACES_HEADER_FILE} ${CLIENT_ISO_SUBSPACES_HEADER_FILE} ${CONSTRUCTORS_HEADER_FILE} ${WINDOW_CONSTRUCTORS_FILE} ${WORKERGLOBALSCOPE_CONSTRUCTORS_FILE} ${DEDICATEDWORKERGLOBALSCOPE_CONSTRUCTORS_FILE}
    PP_EXTRA_ARGS
        --isoSubspacesHeaderFile ${ISO_SUBSPACES_HEADER_FILE}
        --clientISOSubspacesHeaderFile ${CLIENT_ISO_SUBSPACES_HEADER_FILE}
        --constructorsHeaderFile ${CONSTRUCTORS_HEADER_FILE}
        --windowConstructorsFile ${WINDOW_CONSTRUCTORS_FILE}
        --workerGlobalScopeConstructorsFile ${WORKERGLOBALSCOPE_CONSTRUCTORS_FILE}
        --dedicatedWorkerGlobalScopeConstructorsFile ${DEDICATEDWORKERGLOBALSCOPE_CONSTRUCTORS_FILE}
        --serviceWorkerGlobalScopeConstructorsFile ${SERVICEWORKERGLOBALSCOPE_CONSTRUCTORS_FILE}
        --sharedWorkerGlobalScopeConstructorsFile ${SHAREDWORKERGLOBALSCOPE_CONSTRUCTORS_FILE}
        --workletGlobalScopeConstructorsFile ${WORKLETGLOBALSCOPE_CONSTRUCTORS_FILE}
        --paintWorkletGlobalScopeConstructorsFile ${PAINTWORKLETGLOBALSCOPE_CONSTRUCTORS_FILE}
        --audioWorkletGlobalScopeConstructorsFile ${AUDIOWORKLETGLOBALSCOPE_CONSTRUCTORS_FILE})

list(APPEND WebCore_DEPENDENCIES WebCoreBindings WebCore_CopyPrivateHeaders)

if (ENABLE_WEBINSPECTORUI)
    list(APPEND WebCore_DEPENDENCIES WebInspectorUI)
endif ()

if (ENABLE_WEBCORE_TEST_SUPPORT)
    GENERATE_BINDINGS(WebCoreTestSupportBindings
        OUTPUT_SOURCE WebCoreTestSupport_SOURCES
        INPUT_FILES ${WebCoreTestSupport_IDL_FILES}
        BASE_DIR ${WEBCORE_DIR}
        INCLUDED_FILES ${WebCore_IDL_FILES} ${WebCore_SUPPLEMENTAL_IDL_FILES}
        FEATURES ${FEATURE_DEFINES_JAVASCRIPT}
        DESTINATION ${WebCore_DERIVED_SOURCES_DIR}
        GENERATOR JS)

    # WebCoreTestSupportBindings needs to have a direct or indirect
    # dependency to WebCoreBindings for CMake Visual Studio generator to
    # eliminate duplicated custom commands. Otherwise,
    # GenerateSettings.rb will be triggered in both projects.
    add_dependencies(WebCoreTestSupportBindings WebCoreBindings)
endif ()

# WebCore JS Builtins

set(WebCore_BUILTINS_SOURCES
    ${WEBCORE_DIR}/Modules/compression/CompressionStream.js
    ${WEBCORE_DIR}/Modules/compression/DecompressionStream.js
    ${WEBCORE_DIR}/Modules/streams/ByteLengthQueuingStrategy.js
    ${WEBCORE_DIR}/Modules/streams/CountQueuingStrategy.js
    ${WEBCORE_DIR}/Modules/streams/ReadableStreamDefaultController.js
    ${WEBCORE_DIR}/Modules/streams/ReadableStreamInternals.js
    ${WEBCORE_DIR}/Modules/streams/ReadableStreamDefaultReader.js
    ${WEBCORE_DIR}/Modules/streams/StreamInternals.js
    ${WEBCORE_DIR}/Modules/streams/TransformStreamDefaultController.js
    ${WEBCORE_DIR}/Modules/streams/TransformStreamInternals.js
    ${WEBCORE_DIR}/Modules/streams/WritableStreamDefaultController.js
    ${WEBCORE_DIR}/Modules/streams/WritableStreamInternals.js
    ${WEBCORE_DIR}/dom/TextDecoderStream.js
    ${WEBCORE_DIR}/dom/TextEncoderStream.js
    ${WEBCORE_DIR}/bindings/js/JSDOMBindingInternals.js
    ${WEBCORE_DIR}/inspector/CommandLineAPIModuleSource.js
)

set(BUILTINS_GENERATOR_SCRIPTS
    ${JavaScriptCore_SCRIPTS_DIR}/wkbuiltins.py
    ${JavaScriptCore_SCRIPTS_DIR}/builtins_generator.py
    ${JavaScriptCore_SCRIPTS_DIR}/builtins_model.py
    ${JavaScriptCore_SCRIPTS_DIR}/builtins_templates.py
    ${JavaScriptCore_SCRIPTS_DIR}/builtins_generate_combined_header.py
    ${JavaScriptCore_SCRIPTS_DIR}/builtins_generate_combined_implementation.py
    ${JavaScriptCore_SCRIPTS_DIR}/builtins_generate_separate_header.py
    ${JavaScriptCore_SCRIPTS_DIR}/builtins_generate_separate_implementation.py
    ${JavaScriptCore_SCRIPTS_DIR}/builtins_generate_wrapper_header.py
    ${JavaScriptCore_SCRIPTS_DIR}/builtins_generate_wrapper_implementation.py
    ${JavaScriptCore_SCRIPTS_DIR}/builtins_generate_internals_wrapper_header.py
    ${JavaScriptCore_SCRIPTS_DIR}/builtins_generate_internals_wrapper_implementation.py
    ${JavaScriptCore_SCRIPTS_DIR}/generate-js-builtins.py
    ${JavaScriptCore_SCRIPTS_DIR}/lazywriter.py
)

foreach (_builtinSource ${WebCore_BUILTINS_SOURCES})
    get_filename_component(_objectName ${_builtinSource} NAME_WE)
    add_custom_command(
        OUTPUT ${WebCore_DERIVED_SOURCES_DIR}/${_objectName}Builtins.cpp
               ${WebCore_DERIVED_SOURCES_DIR}/${_objectName}Builtins.h
        MAIN_DEPENDENCY ${_builtinSource}
        DEPENDS ${BUILTINS_GENERATOR_SCRIPTS}
        COMMAND ${PYTHON_EXECUTABLE} ${JavaScriptCore_SCRIPTS_DIR}/generate-js-builtins.py --framework WebCore --output-directory ${WebCore_DERIVED_SOURCES_DIR} ${_builtinSource}
        VERBATIM)
    list(APPEND WebCore_DERIVED_BUILTIN_HEADERS ${WebCore_DERIVED_SOURCES_DIR}/${_objectName}Builtins.h)
endforeach ()

add_custom_command(
    OUTPUT ${WebCore_DERIVED_SOURCES_DIR}/WebCoreJSBuiltins.cpp
           ${WebCore_DERIVED_SOURCES_DIR}/WebCoreJSBuiltinInternals.cpp
           ${WebCore_DERIVED_SOURCES_DIR}/WebCoreJSBuiltins.h
           ${WebCore_DERIVED_SOURCES_DIR}/WebCoreJSBuiltinInternals.h
    DEPENDS ${BUILTINS_GENERATOR_SCRIPTS} ${WebCore_DERIVED_BUILTIN_HEADERS} ${WebCore_BUILTINS_SOURCES}
    COMMAND ${PYTHON_EXECUTABLE} ${JavaScriptCore_SCRIPTS_DIR}/generate-js-builtins.py --wrappers-only --framework WebCore --output-directory ${WebCore_DERIVED_SOURCES_DIR} ${WebCore_BUILTINS_SOURCES}
    VERBATIM)
list(APPEND WebCore_SOURCES
    ${WebCore_DERIVED_SOURCES_DIR}/WebCoreJSBuiltins.cpp
    ${WebCore_DERIVED_SOURCES_DIR}/WebCoreJSBuiltinInternals.cpp)


GENERATE_DOM_NAMES(HTML ${WEBCORE_DIR}/html/HTMLAttributeNames.in ${WEBCORE_DIR}/html/HTMLTagNames.in)
list(APPEND WebCore_SOURCES ${WebCore_DERIVED_SOURCES_DIR}/HTMLNames.cpp ${WebCore_DERIVED_SOURCES_DIR}/HTMLElementFactory.cpp ${WebCore_DERIVED_SOURCES_DIR}/JSHTMLElementWrapperFactory.cpp)


GENERATE_EVENT_FACTORY(${WEBCORE_DIR}/dom/EventInterfaces.in Event)
list(APPEND WebCore_SOURCES ${WebCore_DERIVED_SOURCES_DIR}/EventInterfaces.h)
list(APPEND WebCore_SOURCES ${WebCore_DERIVED_SOURCES_DIR}/EventFactory.cpp)


GENERATE_EVENT_FACTORY(${WEBCORE_DIR}/dom/EventTargetFactory.in EventTarget)
list(APPEND WebCore_SOURCES ${WebCore_DERIVED_SOURCES_DIR}/EventTargetInterfaces.h)
list(APPEND WebCore_SOURCES ${WebCore_DERIVED_SOURCES_DIR}/EventTargetFactory.cpp)


GENERATE_EVENT_NAMES(${WEBCORE_DIR}/dom/EventNames.json)
list(APPEND WebCore_SOURCES ${WebCore_DERIVED_SOURCES_DIR}/EventNames.h)
list(APPEND WebCore_SOURCES ${WebCore_DERIVED_SOURCES_DIR}/EventNames.cpp)


GENERATE_FONT_NAMES(${WEBCORE_DIR}/css/WebKitFontFamilyNames.in)
list(APPEND WebCore_SOURCES ${WebCore_DERIVED_SOURCES_DIR}/WebKitFontFamilyNames.cpp)


GENERATE_DOM_NAMES(MathML ${WEBCORE_DIR}/mathml/mathattrs.in ${WEBCORE_DIR}/mathml/mathtags.in)
list(APPEND WebCore_SOURCES ${WebCore_DERIVED_SOURCES_DIR}/MathMLNames.cpp)
if (ENABLE_MATHML)
    list(APPEND WebCore_SOURCES ${WebCore_DERIVED_SOURCES_DIR}/MathMLElementFactory.cpp ${WebCore_DERIVED_SOURCES_DIR}/JSMathMLElementWrapperFactory.cpp)
endif ()

GENERATE_DOM_NAMES(SVG ${WEBCORE_DIR}/svg/svgattrs.in ${WEBCORE_DIR}/svg/svgtags.in)
list(APPEND WebCore_SOURCES ${WebCore_DERIVED_SOURCES_DIR}/SVGNames.cpp)

list(APPEND WebCore_SOURCES ${WebCore_DERIVED_SOURCES_DIR}/SVGElementFactory.cpp ${WebCore_DERIVED_SOURCES_DIR}/JSSVGElementWrapperFactory.cpp)

GENERATE_DOM_NAMES(XLink ${WEBCORE_DIR}/svg/xlinkattrs.in)
list(APPEND WebCore_SOURCES ${WebCore_DERIVED_SOURCES_DIR}/XLinkNames.cpp)


GENERATE_DOM_NAMES(XMLNS ${WEBCORE_DIR}/xml/xmlnsattrs.in)
list(APPEND WebCore_SOURCES ${WebCore_DERIVED_SOURCES_DIR}/XMLNSNames.cpp)

GENERATE_DOM_NAMES(XML ${WEBCORE_DIR}/xml/xmlattrs.in)
list(APPEND WebCore_SOURCES ${WebCore_DERIVED_SOURCES_DIR}/XMLNames.cpp)

GENERATE_DOM_NAME_ENUM(TagName)
list(APPEND WebCore_SOURCES ${WebCore_DERIVED_SOURCES_DIR}/TagName.cpp)

GENERATE_DOM_NAME_ENUM(NodeName)
list(APPEND WebCore_SOURCES ${WebCore_DERIVED_SOURCES_DIR}/NodeName.cpp)

GENERATE_DOM_NAME_ENUM(Namespace)
list(APPEND WebCore_SOURCES ${WebCore_DERIVED_SOURCES_DIR}/Namespace.cpp)

list(APPEND WebCore_UNIFIED_SOURCE_EXCLUDES "(^|/)HTMLDocumentParserFastPath\\.cpp( |$)")
list(APPEND WebCore_UNIFIED_SOURCE_EXCLUDES
    "(^|/)HTMLTokenizer\\.cpp( |$)"
    "(^|/)WebVTTTokenizer\\.cpp( |$)"
    "(^|/)XMLDocumentParserLibxml2\\.cpp( |$)")
list(APPEND WebCore_UNIFIED_SOURCE_EXCLUDES "(^|/)CSSTokenizer\\.cpp( |$)")
list(APPEND WebCore_UNIFIED_SOURCE_EXCLUDES "(^|/)CSSParserFastPaths\\.cpp( |$)")
list(APPEND WebCore_UNIFIED_SOURCE_EXCLUDES "(^|/)CSSPropertyParserSwift\\.cpp( |$)")
# The transform sources that call style/values/transforms/*Swift.swift include WebCore-Swift.h, so they compile
# in WebCore_SwiftInterop, after WebCore's Swift module.
set(_webcore_style_transforms_swift_interop_sources
    style/values/transforms/StyleRotate.cpp
    style/values/transforms/StyleScale.cpp
    style/values/transforms/StyleTransformFunction.cpp
    style/values/transforms/StyleTransformList.cpp
    style/values/transforms/StyleTranslate.cpp
    style/values/transforms/functions/StyleTransformFunctionBase.cpp)
# The calc sources that call CSSCalcSwift.swift include WebCore-Swift.h, so they compile
# in WebCore_SwiftInterop, after WebCore's Swift module.
set(_webcore_css_calc_swift_interop_sources
    css/calc/CSSCalcTree+Evaluation.cpp
    css/calc/CSSCalcTree+Parser.cpp
    css/calc/CSSCalcTree+Serialization.cpp
    css/calc/CSSCalcTree+Simplification.cpp
    style/calc/StyleCalculationTree+Conversion.cpp
    style/calc/StyleCalculationTree+Evaluation.cpp
    style/calc/StyleCalculationTree+Substitution.cpp
    style/calc/StyleCalculationTree.cpp)
foreach (_source IN LISTS _webcore_css_calc_swift_interop_sources)
    get_filename_component(_name "${_source}" NAME)
    string(REPLACE "+" "\\+" _name "${_name}")
    string(REPLACE "." "\\." _name "${_name}")
    list(APPEND WebCore_UNIFIED_SOURCE_EXCLUDES "(^|/)${_name}( |$)")
endforeach ()
set(_webcore_css_selector_swift_interop_sources
    css/CSSSelectorSwiftInterop.cpp
)
foreach (_source IN LISTS _webcore_css_selector_swift_interop_sources)
    get_filename_component(_name "${_source}" NAME)
    string(REPLACE "+" "\\+" _name "${_name}")
    string(REPLACE "." "\\." _name "${_name}")
    list(APPEND WebCore_UNIFIED_SOURCE_EXCLUDES "(^|/)${_name}( |$)")
endforeach ()
# The CSS value sources that call CSS*Swift.swift and Color*Swift.swift include WebCore-Swift.h, so they compile
# in WebCore_SwiftInterop, after WebCore's Swift module.
set(_webcore_css_values_swift_interop_sources
    css/CSSPrimitiveValue.cpp
    css/CSSUnits.cpp
    css/CSSValue.cpp
    css/CSSValuesSwiftBridge.cpp

    css/deprecated-cssom/DeprecatedCSSOMPrimitiveValue.cpp

    css/values/color/CSSKeywordColor.cpp

    css/values/primitives/CSSPrimitiveNumericTypes+ComputedStyleDependencies.cpp
    css/values/primitives/CSSPrimitiveNumericUnits.cpp
    css/values/primitives/CSSUnevaluatedCalc.cpp

    platform/graphics/ColorConversion.cpp
    platform/graphics/ColorGamutMapping.cpp
    platform/graphics/ColorSerialization.cpp

    style/computed/StyleComputedStyle.cpp
    style/computed/StyleComputedStyleBase.cpp

    style/values/primitives/StyleLengthResolution.cpp
)
foreach (_source IN LISTS _webcore_css_values_swift_interop_sources)
    get_filename_component(_name "${_source}" NAME)
    string(REPLACE "+" "\\+" _name "${_name}")
    string(REPLACE "." "\\." _name "${_name}")
    list(APPEND WebCore_UNIFIED_SOURCE_EXCLUDES "(^|/)${_name}( |$)")
endforeach ()
list(APPEND WebCore_UNIFIED_SOURCE_EXCLUDES "(^|/)HTMLPreloadScanner\\.cpp( |$)")
# The WebAuthn sources that forward to the WebAuthn Swift include WebCore-Swift.h, so they compile
# in WebCore_SwiftInterop, after WebCore's Swift module.
set(_webcore_webauthn_swift_interop_sources
    Modules/credentialmanagement/CredentialsContainer.cpp

    Modules/webauthn/AuthenticationExtensionsClientInputs.cpp
    Modules/webauthn/AuthenticationExtensionsClientOutputs.cpp
    Modules/webauthn/AuthenticatorCoordinator.cpp
    Modules/webauthn/PublicKeyCredential.cpp
    Modules/webauthn/WebAuthenticationUtils.cpp
    Modules/webauthn/WellKnownOriginList.cpp

    Modules/webauthn/cbor/CBORBytes.cpp

    Modules/webauthn/fido/AuthenticatorGetInfoResponse.cpp
    Modules/webauthn/fido/Pin.cpp)
# MediaConstraintsEvaluation.cpp calls MediaConstraintsEngine.swift, so it compiles in WebCore_SwiftInterop (the Apple
# ports list it with their own Swift interop sources, below).
if (ENABLE_MEDIA_STREAM AND NOT APPLE)
    list(APPEND WebCore_UNIFIED_SOURCE_EXCLUDES "(^|/)MediaConstraintsEvaluation\\.cpp( |$)")
endif ()
if (ENABLE_WEB_AUTHN)
    list(APPEND WebCore_UNIFIED_SOURCE_EXCLUDES
        "(^|/)CredentialsContainer\\.cpp( |$)"
        "(^|/)AuthenticationExtensionsClientInputs\\.cpp( |$)"
        "(^|/)AuthenticationExtensionsClientOutputs\\.cpp( |$)"
        "(^|/)AuthenticatorCoordinator\\.cpp( |$)"
        "(^|/)PublicKeyCredential\\.cpp( |$)"
        "(^|/)WebAuthenticationUtils\\.cpp( |$)"
        "(^|/)WellKnownOriginList\\.cpp( |$)"
        "(^|/)CBORBytes\\.cpp( |$)"
        "(^|/)AuthenticatorGetInfoResponse\\.cpp( |$)"
        "(^|/)Pin\\.cpp( |$)")
    # PlatformCocoa.cmake also lists the first two in WebCore_SOURCES.
    list(REMOVE_ITEM WebCore_SOURCES ${_webcore_webauthn_swift_interop_sources})
endif ()

# The C++ of WebCore's Swift ports that includes WebCore-Swift.h compiles in WebCore_SwiftInterop, after WebCore's
# Swift module, on every port.
set(_webcore_swift_interop_sources_all_ports
    Modules/indexeddb/server/IDBSerialization.cpp
    Modules/indexeddb/server/IDBServer.cpp
    html/parser/HTMLDocumentParserFastPath.cpp
    html/parser/HTMLTokenizer.cpp
    html/track/WebVTTTokenizer.cpp
    xml/parser/XMLDocumentParserLibxml2.cpp
    css/parser/CSSTokenizer.cpp
    css/parser/CSSParserFastPaths.cpp
    ${_webcore_css_calc_swift_interop_sources}
    ${_webcore_css_selector_swift_interop_sources}
    ${_webcore_css_values_swift_interop_sources}
    css/parser/CSSPropertyParserSwift.cpp
    css/parser/CSSParserSwiftState.cpp
    css/parser/CSSParserToken.cpp
    css/typedom/CSSTypedOMPropertyMapSwiftBridge.cpp
    css/typedom/CSSTypedOMSwiftBridge.cpp
    css/typedom/CSSTypedOMValuesSwiftBridge.cpp
    css/CSSCounterStyleDescriptors.cpp
    css/CSSCounterStyleRegistry.cpp
    css/CSSCounterStyleRule.cpp
    css/CSSMarkup.cpp
    css/CSSStyleProperties.cpp
    css/ShorthandSerializer.cpp
    css/StyleProperties.cpp

    dom/TextEncoderStreamEncoder.cpp
    ${_webcore_style_transforms_swift_interop_sources}
    html/parser/HTMLPreloadScanner.cpp
    html/parser/HTMLDocumentParser.cpp

    loader/TextResourceDecoder.cpp
    platform/graphics/transforms/TransformationMatrix.cpp
    page/scrolling/ScrollingTree.cpp
    page/scrolling/ScrollingTreeLatchingController.cpp
    page/scrolling/ScrollingTreeScrollingNode.cpp
    page/scrolling/ThreadedScrollingTree.cpp
    page/scrolling/ThreadedScrollingTreeScrollingNodeDelegate.cpp
    platform/KeyboardScrollingAnimator.cpp
    platform/ScrollAnimator.cpp
    platform/ScrollView.cpp
    platform/ScrollableArea.cpp
    platform/ScrollingEffectsController.cpp
    rendering/RenderLayerOwnership.cpp)
# The RenderLayer subsystem is Swift on every port (its C++ is deleted), as in WebCore.xcodeproj; the sources are added
# to WebCore below.
set(WebCore_RENDER_LAYER_SWIFT_SOURCES
    rendering/LayerAncestorClippingStack.swift
    rendering/RenderBox.swift
    rendering/RenderBoxModelObject.swift
    rendering/RenderElementLayers.swift
    rendering/RenderGeometryMap.swift
    rendering/RenderLayerAncestorWalks.swift
    rendering/RenderLayerBacking.swift
    rendering/RenderLayerBackingSVGAdditions.swift
    rendering/RenderLayerCompositor.swift
    rendering/RenderLayerFilters.swift
    rendering/RenderLayerModelObjectLayer.swift
    rendering/RenderLayerOwners.swift
    rendering/RenderLayerPaintOrderLists.swift
    rendering/RenderLayerSVGAdditions.swift
    rendering/RenderLayerScrollableArea.swift
    rendering/RenderLayerTree.swift
    rendering/RenderMarquee.swift
    rendering/RenderObject.swift
    rendering/RenderReplica.swift
    rendering/RenderTreeAsText.swift
    rendering/RenderView.swift
    rendering/RenderViewTransitionCapture.swift
    rendering/UniqueOwner.swift
)
# Members of the service worker server that are implemented only in Swift, on every port, as in WebCore.xcodeproj;
# the sources are added to WebCore below.
set(WebCore_SERVICE_WORKER_SWIFT_SOURCES
    workers/service/ServiceWorkerRoute.swift

    workers/service/server/SWOriginStore.swift
    workers/service/server/SWServer.swift
    workers/service/server/SWServerRegistration.swift
    workers/service/server/SWServerToContextConnection.swift
    workers/service/server/SWServerWorker.swift
)
# Members of the media source classes that are implemented only in Swift, on every port with media source, as in
# WebCore.xcodeproj; the sources are added to WebCore below.
set(WebCore_MEDIA_SOURCE_SWIFT_SOURCES
    platform/graphics/MediaSourcePrivate.swift
    platform/graphics/MediaSourceSwiftTypes.swift
    platform/graphics/SourceBufferPrivate.swift
    platform/graphics/TrackBuffer.swift
)
# The audio DSP is Swift on every port with Web Audio (there is no C++ for it). Its interop .cpp files include
# WebCoreSwift-Generated.h, so they build in WebCore_SwiftInterop, like the other ports' above; the Swift
# sources are added to WebCore below.
set(WebCore_AUDIO_DSP_SWIFT_SOURCES
    AudioDSP.swift

    Modules/webaudio/BiquadKernel.swift
    Modules/webaudio/CompressorKernel.swift
    Modules/webaudio/DelayKernel.swift
    Modules/webaudio/IIRKernel.swift
    Modules/webaudio/WaveShaperKernel.swift

    platform/audio/AudioResampler.swift
    platform/audio/PannerGeometry.swift
)
# The WebGPU DOM objects' members implemented in Swift, on every port, as in WebCore.xcodeproj; the sources are added
# to WebCore below.
set(WebCore_WEBGPU_DOM_SWIFT_SOURCES
    Modules/WebGPU/GPU.swift
    Modules/WebGPU/GPUAdapter.swift
    Modules/WebGPU/GPUBindGroup.swift
    Modules/WebGPU/GPUBindGroupLayout.swift
    Modules/WebGPU/GPUBuffer.swift
    Modules/WebGPU/GPUCommandEncoder.swift
    Modules/WebGPU/GPUCompilationInfo.swift
    Modules/WebGPU/GPUCompilationMessage.swift
    Modules/WebGPU/GPUCompositorIntegration.swift
    Modules/WebGPU/GPUComputePassEncoder.swift
    Modules/WebGPU/GPUDescriptorConversions.swift
    Modules/WebGPU/GPUDescriptorJSON.swift
    Modules/WebGPU/GPUDevice.swift
    Modules/WebGPU/GPUDeviceLostInfo.swift
    Modules/WebGPU/GPUEnumConverters.swift
    Modules/WebGPU/GPUExternalTexture.swift
    Modules/WebGPU/GPUFeatureName.swift
    Modules/WebGPU/GPUPipelineLayout.swift
    Modules/WebGPU/GPUPipelineStates.swift
    Modules/WebGPU/GPUPresentationContext.swift
    Modules/WebGPU/GPUQuerySet.swift
    Modules/WebGPU/GPUQueue+ExternalImage.swift
    Modules/WebGPU/GPUQueue+PixelKernels.swift
    Modules/WebGPU/GPUQueue.swift
    Modules/WebGPU/GPURenderBundle.swift
    Modules/WebGPU/GPURenderBundleEncoder.swift
    Modules/WebGPU/GPURenderPassEncoder.swift
    Modules/WebGPU/GPUSampler.swift
    Modules/WebGPU/GPUSupportedLimits.swift
    Modules/WebGPU/GPUTexture.swift
    Modules/WebGPU/GPUTextureFormat.swift
    Modules/WebGPU/GPUTextureView.swift
    Modules/WebGPU/GPUUncapturedErrorEvent.swift
    Modules/WebGPU/GPUVertexFormat.swift
)
if (ENABLE_WEB_AUDIO)
    list(APPEND _webcore_swift_interop_sources_all_ports
        Modules/webaudio/BiquadDSPKernel.cpp
        Modules/webaudio/DelayDSPKernel.cpp
        Modules/webaudio/IIRDSPKernel.cpp
        Modules/webaudio/WaveShaperDSPKernel.cpp

        platform/audio/AudioResampler.cpp
        platform/audio/Cone.cpp
        platform/audio/DirectConvolver.cpp
        platform/audio/Distance.cpp
        platform/audio/DynamicsCompressor.cpp
        platform/audio/DynamicsCompressorKernel.cpp
        platform/audio/EqualPowerPanner.cpp
        platform/audio/SincResampler.cpp
        platform/audio/StereoPanner.cpp
        platform/audio/VectorMath.cpp
        platform/audio/ZeroPole.cpp)
endif ()
# The C++ of the Swift ports that only the Apple ports have.
set(_webcore_swift_interop_sources_apple
    page/scrolling/mac/ScrollerPairMac.mm
    page/scrolling/mac/ScrollingTreeScrollingNodeDelegateMac.mm
    platform/graphics/cg/ImageDecoderCG.cpp
    platform/mac/ScrollAnimatorMac.mm
    platform/mac/ScrollbarsControllerMac.mm
    platform/mac/ScrollingEffectsController.mm

    rendering/mac/RenderThemeMac.mm

    loader/HTTPHeaderField.cpp
    loader/LinkHeader.cpp
    loader/PrivateClickMeasurement.cpp
    loader/ServerTimingParser.cpp

    loader/cocoa/PrivateClickMeasurementCocoa.mm

    platform/ReferrerPolicy.cpp
    platform/network/CacheValidation.cpp
    platform/network/HTTPParsers.cpp
    platform/network/ParsedContentRange.cpp
    platform/network/ParsedContentType.cpp
    platform/network/RFC8941.cpp)
set(_webcore_swift_interop_excludes ${_webcore_swift_interop_sources_all_ports})
if (APPLE)
    list(APPEND _webcore_swift_interop_excludes ${_webcore_swift_interop_sources_apple})
endif ()
# The C++ of WebCore's Swift that every port builds and that, until the Win port built it, only the Apple ports listed:
# the HTML microsyntaxes, the HTTP header parsers, Content Security Policy, the graphics filters, pixel conversion,
# shadow blur and the media parsers. On the other ports they build in WebCore_SwiftInterop (below).
set(_webcore_swift_interop_sources_not_apple
    html/parser/HTMLMetaCharsetParser.cpp
    html/parser/HTMLParserIdioms.cpp
    html/parser/HTMLSrcsetParser.cpp
    loader/HTTPHeaderField.cpp
    loader/LinkHeader.cpp
    loader/PrivateClickMeasurement.cpp
    loader/ServerTimingParser.cpp
    page/csp/ContentSecurityPolicy.cpp
    platform/DateComponents.cpp
    platform/graphics/AnnexBUtilities.cpp
    platform/graphics/AV1Utilities.cpp
    platform/graphics/filters/FEColorMatrix.cpp
    platform/graphics/filters/FEConvolveMatrix.cpp
    platform/graphics/filters/FEDisplacementMap.cpp
    platform/graphics/filters/FEDropShadow.cpp
    platform/graphics/filters/FEGaussianBlur.cpp
    platform/graphics/filters/FEOffset.cpp
    platform/graphics/filters/Filter.cpp
    platform/graphics/filters/FilterEffect.cpp
    platform/graphics/filters/FilterResults.cpp
    platform/graphics/H264Utilities.cpp
    platform/graphics/HEVCBitstreamParser.cpp
    platform/graphics/HEVCUtilities.cpp
    platform/graphics/ImageBufferBackend.cpp
    platform/graphics/iso/ISOBox.cpp
    platform/graphics/iso/ISOOriginalFormatBox.cpp
    platform/graphics/iso/ISOProtectionSchemeInfoBox.cpp
    platform/graphics/iso/ISOProtectionSystemSpecificHeaderBox.cpp
    platform/graphics/iso/ISOSchemeInformationBox.cpp
    platform/graphics/iso/ISOSchemeTypeBox.cpp
    platform/graphics/iso/ISOTrackEncryptionBox.cpp
    platform/graphics/iso/ISOVTTCue.cpp
    platform/graphics/PixelBufferConversion.cpp
    platform/graphics/ShadowBlur.cpp
    platform/graphics/ShareableBitmap.cpp
    platform/graphics/VP9Utilities.cpp
    platform/network/CacheValidation.cpp
    platform/network/HTTPParsers.cpp
    platform/network/ParsedContentRange.cpp
    platform/network/ParsedContentType.cpp
    platform/network/RFC8941.cpp
    platform/ReferrerPolicy.cpp
    rendering/CSSFilterRenderer.cpp
    svg/graphics/filters/SVGFilterRenderer.cpp)
if (NOT APPLE)
    list(APPEND _webcore_swift_interop_excludes ${_webcore_swift_interop_sources_not_apple})
endif ()
foreach (_source IN LISTS _webcore_swift_interop_excludes)
    string(REGEX REPLACE "^.*/" "" _name "${_source}")
    string(REPLACE "+" "\\+" _name "${_name}")
    string(REPLACE "." "\\." _name "${_name}")
    list(APPEND WebCore_UNIFIED_SOURCE_EXCLUDES "(^|/)${_name}( |$)")
endforeach ()
list(REMOVE_DUPLICATES WebCore_UNIFIED_SOURCE_EXCLUDES)
# Some of them are also in a platform's WebCore_SOURCES, outside the unified sources.
list(REMOVE_ITEM WebCore_SOURCES ${_webcore_swift_interop_excludes})

if (APPLE)
    # C++ sources that include WebCore-Swift.h. They build in the WebCore_SwiftInterop subtarget,
    # which is ordered after the Swift compile that generates WebCoreSwift-Generated.h, so keep them
    # out of the unified sources.
    set(WebCore_SWIFT_INTEROP_SOURCES
        Modules/ShapeDetection/Implementation/Cocoa/BarcodeDetectorImplementation.mm
        Modules/ShapeDetection/Implementation/Cocoa/FaceDetectorImplementation.mm
        Modules/ShapeDetection/Implementation/Cocoa/TextDetectorImplementation.mm

        platform/audio/cocoa/AudioOutputUnit.cpp
        platform/audio/cocoa/AudioSampleBufferList.cpp
        platform/audio/cocoa/CAAudioStreamDescription.cpp
        platform/audio/cocoa/CARingBuffer.cpp
        platform/audio/cocoa/WebAudioBufferList.cpp
        platform/graphics/PixelBufferConversion.cpp
        platform/cocoa/SharedVideoFrameInfo.mm
        platform/mediastream/MediaConstraintsEvaluation.cpp
        platform/mediastream/cocoa/AVVideoCaptureSource.mm
        platform/mediastream/cocoa/CoreAudioCaptureDeviceManager.cpp

        platform/graphics/ImageBufferBackend.cpp
        platform/graphics/ShadowBlur.cpp
        platform/graphics/ShareableBitmap.cpp

        platform/graphics/cg/GraphicsContextCG.cpp
        platform/graphics/cg/ShareableBitmapCG.mm

        platform/graphics/filters/FEColorMatrix.cpp
        platform/graphics/filters/FEConvolveMatrix.cpp
        platform/graphics/filters/FEDisplacementMap.cpp
        platform/graphics/filters/FEDropShadow.cpp
        platform/graphics/filters/FEGaussianBlur.cpp
        platform/graphics/filters/FEOffset.cpp
        platform/graphics/filters/Filter.cpp
        platform/graphics/filters/FilterEffect.cpp
        platform/graphics/filters/FilterGraphicsBridge.cpp
        platform/graphics/filters/FilterResults.cpp

        platform/graphics/filters/parameters/FEImageBridge.cpp
        platform/graphics/filters/parameters/SourceGraphicBridge.cpp

        rendering/CSSFilterRenderer.cpp

        svg/graphics/filters/SVGFilterRenderer.cpp

        Modules/encryptedmedia/InitDataRegistry.cpp

        platform/encryptedmedia/CDMPrivate.cpp
        platform/encryptedmedia/clearkey/CDMClearKey.cpp

        platform/graphics/AV1Utilities.cpp
        platform/graphics/AnnexBUtilities.cpp
        platform/graphics/H264Utilities.cpp
        platform/graphics/HEVCBitstreamParser.cpp
        platform/graphics/HEVCUtilities.cpp
        platform/graphics/VP9Utilities.cpp

        platform/graphics/avfoundation/AVTrackPrivateAVFObjCImpl.mm
        platform/graphics/avfoundation/AudioVideoRendererAVFObjC.mm
        platform/graphics/avfoundation/CDMFairPlayStreaming.cpp
        platform/graphics/avfoundation/FormatDescriptionUtilities.cpp

        platform/graphics/avfoundation/objc/AVAssetMIMETypeCache.mm
        platform/graphics/avfoundation/objc/MediaPlayerPrivateMediaStreamAVFObjC.mm
        platform/graphics/avfoundation/objc/CDMFairPlayStreamingAVFObjC.mm
        platform/graphics/avfoundation/objc/CDMInstanceFairPlayStreamingAVFObjC.mm
        platform/graphics/avfoundation/objc/CDMSessionAVFoundationObjC.mm
        platform/graphics/avfoundation/objc/MediaPlayerPrivateAVFoundationObjC.mm
        platform/graphics/avfoundation/objc/VideoLayerManagerObjC.mm
        platform/graphics/avfoundation/ISOFairPlayStreamingPsshBox.cpp
        platform/graphics/avfoundation/InbandTextTrackPrivateAVF.cpp

        platform/graphics/cocoa/CMUtilities.mm
        platform/graphics/cocoa/H264UtilitiesCocoa.mm
        platform/graphics/cocoa/HEVCUtilitiesCocoa.mm
        platform/graphics/cocoa/VP9UtilitiesCocoa.mm
        platform/graphics/cocoa/WebCoreDecompressionSession.mm

        platform/graphics/iso/ISOBox.cpp
        platform/graphics/iso/ISOOriginalFormatBox.cpp
        platform/graphics/iso/ISOProtectionSchemeInfoBox.cpp
        platform/graphics/iso/ISOProtectionSystemSpecificHeaderBox.cpp
        platform/graphics/iso/ISOSchemeInformationBox.cpp
        platform/graphics/iso/ISOSchemeTypeBox.cpp
        platform/graphics/iso/ISOTrackEncryptionBox.cpp
        platform/graphics/iso/ISOVTTCue.cpp

        platform/network/cocoa/RangeResponseGenerator.mm
        platform/network/cocoa/WebCoreNSURLSession.mm
    )
    if (ENABLE_WEBGL)
        # The C++ that calls the WebGL island's Swift, through the headers beside its module maps.
        list(APPEND WebCore_SWIFT_INTEROP_SOURCES
            platform/graphics/angle/GLLentMemory.cpp
            platform/graphics/angle/GraphicsContextGLANGLE.cpp
            platform/graphics/cocoa/ANGLECocoaShims.mm
            platform/graphics/cocoa/GraphicsContextGLCocoa.mm)
    endif ()
    foreach (_f IN LISTS WebCore_SWIFT_INTEROP_SOURCES)
        list(APPEND WebCore_UNIFIED_SOURCE_EXCLUDES "(^|/)${_f}( |$)")
    endforeach ()
    # Some of them are also in a platform's WebCore_SOURCES, as members of the unified sources.
    list(REMOVE_ITEM WebCore_SOURCES ${WebCore_SWIFT_INTEROP_SOURCES})
endif ()

# These include WebCore-Swift.h on the Apple ports, so they build in WebCore_SwiftInterop.
if (APPLE)
    set(WebCore_HTML_MICROSYNTAXES_SWIFT_INTEROP_SOURCES
        html/parser/HTMLMetaCharsetParser.cpp
        html/parser/HTMLParserIdioms.cpp
        html/parser/HTMLSrcsetParser.cpp

        platform/DateComponents.cpp
    )
    foreach (_f IN LISTS WebCore_HTML_MICROSYNTAXES_SWIFT_INTEROP_SOURCES)
        cmake_path(GET _f FILENAME _fn)
        list(APPEND WebCore_UNIFIED_SOURCE_EXCLUDES "(^|/)${_fn}( |$)")
    endforeach ()
endif ()

if (APPLE)
    # Includes WebCoreSwift-Generated.h, so it is built in WebCore_SwiftInterop.
    list(APPEND WebCore_UNIFIED_SOURCE_EXCLUDES "(^|/)ContentSecurityPolicy\\.cpp( |$)")
endif ()

# These include WebCore-Swift.h, so they build in WebCore_SwiftInterop.
set(WebCore_SECURITY_POLICIES_SWIFT_INTEROP_SOURCES
    Modules/fetch/FetchHeaders.cpp

    dom/SecurityContext.cpp

    html/PermissionsPolicy.cpp

    loader/CrossOriginAccessControl.cpp
    loader/CrossOriginEmbedderPolicy.cpp
    loader/CrossOriginOpenerPolicy.cpp
    loader/CrossOriginPreflightResultCache.cpp
    loader/DocumentIsolationPolicy.cpp
    loader/IntegrityPolicy.cpp
    loader/OriginAgentClusterPolicy.cpp
    loader/SubresourceIntegrity.cpp

    page/SecurityPolicy.cpp

    platform/network/ResourceResponseBase.cpp
    platform/network/TimingAllowOrigin.cpp
)
foreach (_f IN LISTS WebCore_SECURITY_POLICIES_SWIFT_INTEROP_SOURCES)
    cmake_path(GET _f FILENAME _fn)
    list(APPEND WebCore_UNIFIED_SOURCE_EXCLUDES "(^|/)${_fn}( |$)")
endforeach ()

WEBKIT_COMPUTE_SOURCES(WebCore)

WEBKIT_DEFINE_SUBTARGET_WITH_PREFIX(WebCore WebCoreJSBindings
    PREFIX WebCoreJSBindingsPrefix.h
    PREFIX_LANGUAGES CXX
    DIRS JSBindings bindings)
# WebCoreStyle takes precedence but only has a C++ prefix header. So, when a
# folder appears in both WebCoreStyle and WebCoreDOMAndRendering, WebCoreStyle
# claims its .cpp files and WebCoreDOMAndRendering claims its .mm files.
WEBKIT_DEFINE_SUBTARGET_WITH_PREFIX(WebCore WebCoreStyle
    PREFIX WebCoreStylePrefix.h
    PREFIX_LANGUAGES CXX
    DIRS css cssjit layout rendering style
    CHAIN_PARENT WebCoreDOMAndRendering)
WEBKIT_DEFINE_SUBTARGET_WITH_PREFIX(WebCore WebCoreDOMAndRendering
    PREFIX WebCoreDOMAndRenderingPrefix.h
    PREFIX_LANGUAGES CXX OBJCXX
    DIRS accessibility animation css cssjit dom domjit editing history html
         layout loader page plugins rendering storage style svg workers
         worklets xml)
WEBKIT_DEFINE_SUBTARGET_WITH_PREFIX(WebCore WebCoreInspector
    PREFIX WebCoreInspectorPrefix.h
    PREFIX_LANGUAGES CXX
    DIRS inspector)
WEBKIT_DEFINE_SUBTARGET_WITH_PREFIX(WebCore WebCoreAVFoundation
    PREFIX WebCoreAVFoundationPrefix.h
    PREFIX_LANGUAGES OBJCXX
    DIRS avfoundation)

WEBKIT_ADD_PREFIX_HEADER(WebCore WebCorePrefix.h PREFIX_LANGUAGES CXX OBJCXX)

list(APPEND WebCore_PRIVATE_FRAMEWORK_HEADERS
    ${WebCore_DERIVED_SOURCES_DIR}/DocumentSyncData.serialization.in
    ${WebCore_DERIVED_SOURCES_DIR}/FrameTreeSyncData.serialization.in
    ${WebCore_DERIVED_SOURCES_DIR}/InspectorNativeFunctionParameters.json

    Modules/WebGPU/WebGPU.serialization.in
    Modules/indexeddb/IndexedDB.serialization.in

    page/ActivityState.serialization.in
    page/DragActions.serialization.in
    page/LayoutMilestones.serialization.in
    page/MediaProducer.serialization.in

    platform/LLVMProfiling.h
    platform/PlatformEvent.serialization.in
    platform/PlatformScreen.serialization.in
    platform/PlatformWheelEvent.serialization.in
    platform/ScrollTypes.serialization.in
    platform/SharedTimebase.serialization.in

    platform/audio/PlatformMediaSession.serialization.in

    platform/graphics/InbandTextTrackPrivate.serialization.in

    platform/mediastream/MDNSRegisterError.serialization.in
    platform/network/ProtectionSpaceBase.serialization.in
)

WEBKIT_SYMLINK_FILES(WebCore_CopyPrivateHeaders
    DESTINATION ${WebCore_PRIVATE_HEADERS_DIR}
    FILES ${WebCore_PRIVATE_FRAMEWORK_HEADERS}
    FLATTENED
)
if (APPLE)
    # WebCore_Private.modulemap's umbrella is PrivateHeaders.
    WEBKIT_ADD_UMBRELLA_INVALIDATION_HEADER(WebCore_CopyPrivateHeaders
        DESTINATION ${WebCore_PRIVATE_HEADERS_DIR}
        FILES ${WebCore_PRIVATE_FRAMEWORK_HEADERS}
    )
endif ()
if (NOT USE_HEADER_MAPS)
    list(APPEND WebCore_INTERFACE_DEPENDENCIES WebCore_CopyPrivateHeaders)
    if (ENABLE_WEBCORE_TEST_SUPPORT)
        list(APPEND WebCoreTestSupport_INTERFACE_DEPENDENCIES WebCore_CopyPrivateHeaders)
    endif ()
endif ()

# The Swift side of each C++ file whose members the WebGL port moves to Swift, named for it and beside it, and
# GraphicsContextGLANGLE's members that only call WebCoreWebGL. Every port compiles these.
if (ENABLE_WEBGL)
    set(_webcore_webgl_swift_sources
        ${WEBCORE_DIR}/html/canvas/ANGLEInstancedArrays.swift
        ${WEBCORE_DIR}/html/canvas/EXTBlendMinMax.swift
        ${WEBCORE_DIR}/html/canvas/EXTClipControl.swift
        ${WEBCORE_DIR}/html/canvas/EXTColorBufferFloat.swift
        ${WEBCORE_DIR}/html/canvas/EXTColorBufferHalfFloat.swift
        ${WEBCORE_DIR}/html/canvas/EXTConservativeDepth.swift
        ${WEBCORE_DIR}/html/canvas/EXTDepthClamp.swift
        ${WEBCORE_DIR}/html/canvas/EXTDisjointTimerQuery.swift
        ${WEBCORE_DIR}/html/canvas/EXTDisjointTimerQueryWebGL2.swift
        ${WEBCORE_DIR}/html/canvas/EXTFloatBlend.swift
        ${WEBCORE_DIR}/html/canvas/EXTFragDepth.swift
        ${WEBCORE_DIR}/html/canvas/EXTPolygonOffsetClamp.swift
        ${WEBCORE_DIR}/html/canvas/EXTRenderSnorm.swift
        ${WEBCORE_DIR}/html/canvas/EXTShaderTextureLOD.swift
        ${WEBCORE_DIR}/html/canvas/EXTTextureCompressionBPTC.swift
        ${WEBCORE_DIR}/html/canvas/EXTTextureCompressionRGTC.swift
        ${WEBCORE_DIR}/html/canvas/EXTTextureFilterAnisotropic.swift
        ${WEBCORE_DIR}/html/canvas/EXTTextureMirrorClampToEdge.swift
        ${WEBCORE_DIR}/html/canvas/EXTTextureNorm16.swift
        ${WEBCORE_DIR}/html/canvas/EXTsRGB.swift
        ${WEBCORE_DIR}/html/canvas/KHRParallelShaderCompile.swift
        ${WEBCORE_DIR}/html/canvas/NVShaderNoperspectiveInterpolation.swift
        ${WEBCORE_DIR}/html/canvas/OESDrawBuffersIndexed.swift
        ${WEBCORE_DIR}/html/canvas/OESElementIndexUint.swift
        ${WEBCORE_DIR}/html/canvas/OESFBORenderMipmap.swift
        ${WEBCORE_DIR}/html/canvas/OESSampleVariables.swift
        ${WEBCORE_DIR}/html/canvas/OESShaderMultisampleInterpolation.swift
        ${WEBCORE_DIR}/html/canvas/OESStandardDerivatives.swift
        ${WEBCORE_DIR}/html/canvas/OESTextureFloat.swift
        ${WEBCORE_DIR}/html/canvas/OESTextureFloatLinear.swift
        ${WEBCORE_DIR}/html/canvas/OESTextureHalfFloat.swift
        ${WEBCORE_DIR}/html/canvas/OESTextureHalfFloatLinear.swift
        ${WEBCORE_DIR}/html/canvas/OESVertexArrayObject.swift
        ${WEBCORE_DIR}/html/canvas/WebGL2RenderingContext.swift
        ${WEBCORE_DIR}/html/canvas/WebGLBlendFuncExtended.swift
        ${WEBCORE_DIR}/html/canvas/WebGLClipCullDistance.swift
        ${WEBCORE_DIR}/html/canvas/WebGLColorBufferFloat.swift
        ${WEBCORE_DIR}/html/canvas/WebGLCompressedTextureASTC.swift
        ${WEBCORE_DIR}/html/canvas/WebGLCompressedTextureETC.swift
        ${WEBCORE_DIR}/html/canvas/WebGLCompressedTextureETC1.swift
        ${WEBCORE_DIR}/html/canvas/WebGLCompressedTexturePVRTC.swift
        ${WEBCORE_DIR}/html/canvas/WebGLCompressedTextureS3TC.swift
        ${WEBCORE_DIR}/html/canvas/WebGLCompressedTextureS3TCsRGB.swift
        ${WEBCORE_DIR}/html/canvas/WebGLDebugShaders.swift
        ${WEBCORE_DIR}/html/canvas/WebGLDepthTexture.swift
        ${WEBCORE_DIR}/html/canvas/WebGLDrawBuffers.swift
        ${WEBCORE_DIR}/html/canvas/WebGLDrawInstancedBaseVertexBaseInstance.swift
        ${WEBCORE_DIR}/html/canvas/WebGLFramebuffer.swift
        ${WEBCORE_DIR}/html/canvas/WebGLLoseContext.swift
        ${WEBCORE_DIR}/html/canvas/WebGLMultiDraw.swift
        ${WEBCORE_DIR}/html/canvas/WebGLMultiDrawInstancedBaseVertexBaseInstance.swift
        ${WEBCORE_DIR}/html/canvas/WebGLObject.swift
        ${WEBCORE_DIR}/html/canvas/WebGLPolygonMode.swift
        ${WEBCORE_DIR}/html/canvas/WebGLProgram.swift
        ${WEBCORE_DIR}/html/canvas/WebGLProvokingVertex.swift
        ${WEBCORE_DIR}/html/canvas/WebGLRenderSharedExponent.swift
        ${WEBCORE_DIR}/html/canvas/WebGLRenderingContextBase.swift
        ${WEBCORE_DIR}/html/canvas/WebGLShaderPrecisionFormat.swift
        ${WEBCORE_DIR}/html/canvas/WebGLStencilTexturing.swift
        ${WEBCORE_DIR}/html/canvas/WebGLSync.swift
        ${WEBCORE_DIR}/html/canvas/WebGLTexture.swift
        ${WEBCORE_DIR}/html/canvas/WebGLTransformFeedback.swift
        ${WEBCORE_DIR}/html/canvas/WebGLUniformLocation.swift
        ${WEBCORE_DIR}/html/canvas/WebGLUtilities.swift
        ${WEBCORE_DIR}/html/canvas/WebGLVertexArrayObjectBase.swift
        ${WEBCORE_DIR}/platform/graphics/GraphicsContextGL.swift
        ${WEBCORE_DIR}/platform/graphics/GraphicsContextGLImageExtractor.swift
        ${WEBCORE_DIR}/platform/graphics/angle/GraphicsContextGLANGLE.swift
    )
endif ()

if (APPLE)
    target_sources(WebCore PRIVATE
        ${WEBCORE_DIR}/contentextensions/CombinedURLFilters.swift
        ${WEBCORE_DIR}/contentextensions/CompilerVectors.swift
        ${WEBCORE_DIR}/contentextensions/ContentExtension.swift
        ${WEBCORE_DIR}/contentextensions/ContentExtensionActions.swift
        ${WEBCORE_DIR}/contentextensions/ContentExtensionCompiler.swift
        ${WEBCORE_DIR}/contentextensions/ContentExtensionError.swift
        ${WEBCORE_DIR}/contentextensions/ContentExtensionParser.swift
        ${WEBCORE_DIR}/contentextensions/ContentExtensionRule.swift
        ${WEBCORE_DIR}/contentextensions/ContentExtensionsBackend.swift
        ${WEBCORE_DIR}/contentextensions/ContentExtensionsTesting.swift
        ${WEBCORE_DIR}/contentextensions/ContentRuleListCollection.swift
        ${WEBCORE_DIR}/contentextensions/DFA.swift
        ${WEBCORE_DIR}/contentextensions/DFABytecodeCompiler.swift
        ${WEBCORE_DIR}/contentextensions/DFABytecodeInterpreter.swift
        ${WEBCORE_DIR}/contentextensions/DFACombiner.swift
        ${WEBCORE_DIR}/contentextensions/DFAMinimizer.swift
        ${WEBCORE_DIR}/contentextensions/HashTableSlots.swift
        ${WEBCORE_DIR}/contentextensions/MutableRangeList.swift
        ${WEBCORE_DIR}/contentextensions/NFA.swift
        ${WEBCORE_DIR}/contentextensions/NFAToDFA.swift
        ${WEBCORE_DIR}/contentextensions/OrderedIntegerSet.swift
        ${WEBCORE_DIR}/contentextensions/RegularExpressionSyntaxParser.swift
        ${WEBCORE_DIR}/contentextensions/SerializedNFA.swift
        ${WEBCORE_DIR}/contentextensions/StateTable.swift
        ${WEBCORE_DIR}/contentextensions/Term.swift
        ${WEBCORE_DIR}/contentextensions/URLFilterParser.swift
        ${WEBCORE_DIR}/loader/HTTPHeaderField.swift
        ${WEBCORE_DIR}/loader/LinkHeader.swift
        ${WEBCORE_DIR}/loader/PrivateClickMeasurement.swift
        ${WEBCORE_DIR}/loader/ResourceLoadInfo.swift
        ${WEBCORE_DIR}/loader/ResourceMonitor.swift
        ${WEBCORE_DIR}/loader/ResourceMonitorChecker.swift
        ${WEBCORE_DIR}/loader/ResourceMonitorCheckerEligibilityCallbackHolder.swift
        ${WEBCORE_DIR}/loader/ResourceMonitorCheckerRuleListState.swift
        ${WEBCORE_DIR}/loader/ResourceMonitorPersistence.swift
        ${WEBCORE_DIR}/loader/ResourceMonitorThrottler.swift
        ${WEBCORE_DIR}/loader/ResourceMonitorThrottlerAccessCallbackHolder.swift
        ${WEBCORE_DIR}/loader/ResourceMonitorThrottlerClearCallbackHolder.swift
        ${WEBCORE_DIR}/loader/ServerTimingParser.swift
        ${WEBCORE_DIR}/loader/cocoa/PrivateClickMeasurementCocoa.swift
        ${WEBCORE_DIR}/platform/ReferrerPolicy.swift
        ${WEBCORE_DIR}/platform/network/CacheValidation.swift
        ${WEBCORE_DIR}/platform/network/FormDataBuilder.swift
        ${WEBCORE_DIR}/platform/network/HTTPParsers.swift
        ${WEBCORE_DIR}/platform/network/ParsedContentRange.swift
        ${WEBCORE_DIR}/platform/network/ParsedContentType.swift
        ${WEBCORE_DIR}/platform/network/RFC8941.swift
        ${WEBCORE_DIR}/platform/audio/cocoa/AudioCaptureUnit.swift
        ${WEBCORE_DIR}/platform/audio/cocoa/AudioControlThread.swift
        ${WEBCORE_DIR}/platform/audio/cocoa/AudioOutputUnit.swift
        ${WEBCORE_DIR}/platform/audio/cocoa/AudioSampleBufferList.swift
        ${WEBCORE_DIR}/platform/audio/cocoa/AudioUnitIsland.swift
        ${WEBCORE_DIR}/platform/audio/cocoa/AudioUnitOwner.swift
        ${WEBCORE_DIR}/platform/audio/cocoa/CAAudioStreamDescription.swift
        ${WEBCORE_DIR}/platform/audio/cocoa/CARingBuffer.swift
        ${WEBCORE_DIR}/platform/audio/cocoa/CARingBufferMix.swift
        ${WEBCORE_DIR}/platform/audio/cocoa/CARingBufferPlayout.swift
        ${WEBCORE_DIR}/platform/cocoa/SharedMemoryMapping.swift
        ${WEBCORE_DIR}/platform/graphics/PixelBufferConversion.swift
        ${WEBCORE_DIR}/platform/graphics/Arm64Truncating.swift
        ${WEBCORE_DIR}/platform/graphics/CheckedMath.swift
        ${WEBCORE_DIR}/platform/graphics/PixelConversion.swift
        ${WEBCORE_DIR}/platform/graphics/PixelConversionSIMD.swift
        ${WEBCORE_DIR}/platform/graphics/PixelConversionScalar.swift
        ${WEBCORE_DIR}/platform/graphics/PixelTransfer.swift
        ${WEBCORE_DIR}/platform/graphics/ShadowBlurDrawing.swift
        ${WEBCORE_DIR}/platform/graphics/ShadowBlurGeometry.swift
        ${WEBCORE_DIR}/platform/graphics/ShadowBlurKernel.swift
        ${WEBCORE_DIR}/platform/graphics/ShareableBitmapLayout.swift
        ${WEBCORE_DIR}/platform/graphics/SwiftMediaPlayerClientAdapter.swift
        ${WEBCORE_DIR}/platform/graphics/cg/CGRenderer.swift
        ${WEBCORE_DIR}/platform/mediastream/CaptureSourceDecisions.swift
        ${WEBCORE_DIR}/platform/mediastream/MediaConstraintsEngine.swift
        ${WEBCORE_DIR}/platform/graphics/mac/controls/MacControlPainter.swift
        ${WEBCORE_DIR}/platform/mediastream/cocoa/AudioCaptureController.swift
        ${WEBCORE_DIR}/platform/mediastream/cocoa/AudioCaptureDevices.swift
        ${WEBCORE_DIR}/platform/mediastream/cocoa/CameraCaptureSource.swift
        ${WEBCORE_DIR}/platform/mediastream/cocoa/CaptureSource.swift
        ${WEBCORE_DIR}/platform/mediastream/cocoa/DisplayCaptureSource.swift
        ${WEBCORE_DIR}/platform/mediastream/cocoa/MicrophoneCaptureSource.swift
        ${WEBCORE_DIR}/platform/mediastream/cocoa/MockVideoSource.swift
        ${WEBCORE_DIR}/platform/mock/MockVideoSettings.swift
        ${WEBCORE_DIR}/platform/mediastream/cocoa/ScreenCaptureKitCapturer.swift
        ${WEBCORE_DIR}/platform/mediastream/cocoa/ScreenCaptureKitSharingSessionManager.swift
        ${WEBCORE_DIR}/platform/graphics/cg/ImageBufferSurface.swift
        ${WEBCORE_DIR}/platform/graphics/cg/ShareableBitmapCG.swift
        ${WEBCORE_DIR}/platform/graphics/cocoa/IOSurface.swift
        ${WEBCORE_DIR}/platform/graphics/cocoa/VImageBridge.swift
        ${WEBCORE_DIR}/platform/graphics/cocoa/VImageBridge+BoxConvolve.swift
        ${WEBCORE_DIR}/platform/graphics/cocoa/VImageBridge+ColorMatrix.swift
        ${WEBCORE_DIR}/platform/graphics/cocoa/VImageBridge+Conversion.swift
        ${WEBCORE_DIR}/platform/cocoa/SharedVideoFrameLayout.swift
        ${WEBCORE_DIR}/platform/graphics/coreimage/FEBlendCoreImageApplier.swift
        ${WEBCORE_DIR}/platform/graphics/coreimage/FEColorMatrixCoreImageApplier.swift
        ${WEBCORE_DIR}/platform/graphics/coreimage/FEComponentTransferCoreImageApplier.swift
        ${WEBCORE_DIR}/platform/graphics/coreimage/FECompositeCoreImageApplier.swift
        ${WEBCORE_DIR}/platform/graphics/coreimage/FEConvolveMatrixCoreImageApplier.swift
        ${WEBCORE_DIR}/platform/graphics/coreimage/FEDisplacementMapCoreImageApplier.swift
        ${WEBCORE_DIR}/platform/graphics/coreimage/FEDropShadowCoreImageApplier.swift
        ${WEBCORE_DIR}/platform/graphics/coreimage/FEFloodCoreImageApplier.swift
        ${WEBCORE_DIR}/platform/graphics/coreimage/FEGaussianBlurCoreImageApplier.swift
        ${WEBCORE_DIR}/platform/graphics/coreimage/FEImageCoreImageApplier.swift
        ${WEBCORE_DIR}/platform/graphics/coreimage/FELightingCoreImageApplier.swift
        ${WEBCORE_DIR}/platform/graphics/coreimage/FEMergeCoreImageApplier.swift
        ${WEBCORE_DIR}/platform/graphics/coreimage/FEMorphologyCoreImageApplier.swift
        ${WEBCORE_DIR}/platform/graphics/coreimage/FEOffsetCoreImageApplier.swift
        ${WEBCORE_DIR}/platform/graphics/coreimage/FETileCoreImageApplier.swift
        ${WEBCORE_DIR}/platform/graphics/coreimage/FETurbulenceCoreImageApplier.swift
        ${WEBCORE_DIR}/platform/graphics/coreimage/SourceAlphaCoreImageApplier.swift
        ${WEBCORE_DIR}/platform/graphics/coreimage/SourceGraphicCoreImageApplier.swift
        ${WEBCORE_DIR}/platform/graphics/coreimage/FilterImageCoreImage.swift
        ${WEBCORE_DIR}/platform/graphics/filters/FilterApply.swift
        ${WEBCORE_DIR}/platform/graphics/filters/FilterDescriptions.swift
        ${WEBCORE_DIR}/platform/graphics/filters/FilterEngine.swift
        ${WEBCORE_DIR}/platform/graphics/filters/FilterGeometryMath.swift
        ${WEBCORE_DIR}/platform/graphics/filters/FilterImageImpl.swift
        ${WEBCORE_DIR}/platform/graphics/filters/FilterMath.swift
        ${WEBCORE_DIR}/platform/graphics/filters/LightingModel.swift
        ${WEBCORE_DIR}/platform/graphics/filters/ParallelRows.swift
        ${WEBCORE_DIR}/platform/graphics/filters/software/FEBlendSoftwareApplier.swift
        ${WEBCORE_DIR}/platform/graphics/filters/software/FEColorMatrixSoftwareApplier.swift
        ${WEBCORE_DIR}/platform/graphics/filters/software/FEComponentTransferSoftwareApplier.swift
        ${WEBCORE_DIR}/platform/graphics/filters/software/FECompositeSoftwareApplier.swift
        ${WEBCORE_DIR}/platform/graphics/filters/software/FECompositeSoftwareArithmeticApplier.swift
        ${WEBCORE_DIR}/platform/graphics/filters/software/FEConvolveMatrixSoftwareApplier.swift
        ${WEBCORE_DIR}/platform/graphics/filters/software/FEDisplacementMapSoftwareApplier.swift
        ${WEBCORE_DIR}/platform/graphics/filters/software/FEDropShadowSoftwareApplier.swift
        ${WEBCORE_DIR}/platform/graphics/filters/software/FEFloodSoftwareApplier.swift
        ${WEBCORE_DIR}/platform/graphics/filters/software/FEGaussianBlurSoftwareApplier.swift
        ${WEBCORE_DIR}/platform/graphics/filters/software/FEImageSoftwareApplier.swift
        ${WEBCORE_DIR}/platform/graphics/filters/software/FELightingSoftwareApplier.swift
        ${WEBCORE_DIR}/platform/graphics/filters/software/FELightingSoftwareParallelApplier.swift
        ${WEBCORE_DIR}/platform/graphics/filters/software/FEMergeSoftwareApplier.swift
        ${WEBCORE_DIR}/platform/graphics/filters/software/FEMorphologySoftwareApplier.swift
        ${WEBCORE_DIR}/platform/graphics/filters/software/FEOffsetSoftwareApplier.swift
        ${WEBCORE_DIR}/platform/graphics/filters/software/FETileSoftwareApplier.swift
        ${WEBCORE_DIR}/platform/graphics/filters/software/FETurbulenceSoftwareApplier.swift
        ${WEBCORE_DIR}/platform/graphics/filters/software/SourceAlphaSoftwareApplier.swift
        ${WEBCORE_DIR}/platform/graphics/filters/software/SourceGraphicSoftwareApplier.swift
        ${WEBCORE_DIR}/rendering/CSSFilterRenderer.swift
        ${WEBCORE_DIR}/svg/graphics/filters/SVGFilterRenderer.swift

        ${WEBCORE_DIR}/Modules/encryptedmedia/InitDataRegistry.swift
        ${WEBCORE_DIR}/platform/encryptedmedia/CDMSupportedConfiguration.swift
        ${WEBCORE_DIR}/platform/SwiftDelegateBox.swift
        ${WEBCORE_DIR}/platform/encryptedmedia/clearkey/CDMClearKeyBridge.swift
        ${WEBCORE_DIR}/platform/graphics/AV1Utilities.swift
        ${WEBCORE_DIR}/platform/graphics/H264Utilities.swift
        ${WEBCORE_DIR}/platform/graphics/HEVCBitstreamParser.swift
        ${WEBCORE_DIR}/platform/graphics/HEVCCodecStrings.swift
        ${WEBCORE_DIR}/platform/graphics/SwiftMediaPlayerClientAdapter.swift
        ${WEBCORE_DIR}/platform/graphics/TrackPrivateClientSwiftAdapters.swift
        ${WEBCORE_DIR}/platform/graphics/VP9Utilities.swift
        ${WEBCORE_DIR}/platform/graphics/avfoundation/AudioSourceProviderAVFObjC.swift
        ${WEBCORE_DIR}/platform/graphics/avfoundation/AudioVideoRendererAVFObjC.swift
        ${WEBCORE_DIR}/platform/graphics/avfoundation/CDMFairPlayStreamingParsing.swift
        ${WEBCORE_DIR}/platform/graphics/avfoundation/AVTrackPrivateAVFObjCImpl.swift
        ${WEBCORE_DIR}/platform/graphics/avfoundation/MediaSelectionGroupAVFObjC.swift
        ${WEBCORE_DIR}/platform/graphics/avfoundation/LegacyCDMPrivateAVFObjC.swift
        ${WEBCORE_DIR}/platform/graphics/avfoundation/objc/AudioTrackPrivateAVFObjC.swift
        ${WEBCORE_DIR}/platform/graphics/avfoundation/objc/CDMSessionAVFoundationObjC.swift
        ${WEBCORE_DIR}/platform/graphics/avfoundation/objc/InbandChapterTrackPrivateAVFObjC.swift
        ${WEBCORE_DIR}/platform/graphics/avfoundation/objc/InbandTextTrackPrivateAVFObjC.swift
        ${WEBCORE_DIR}/platform/graphics/avfoundation/objc/MediaPlayerPrivateMediaSourceAVFObjC.swift
        ${WEBCORE_DIR}/platform/graphics/avfoundation/objc/MediaPlayerPrivateMediaStreamAVFObjC.swift
        ${WEBCORE_DIR}/platform/graphics/avfoundation/objc/MediaSampleAVFObjC.swift
        ${WEBCORE_DIR}/platform/graphics/avfoundation/objc/MediaSourcePrivateAVFObjC.swift
        ${WEBCORE_DIR}/platform/graphics/avfoundation/objc/SourceBufferParserAVFObjC.swift
        ${WEBCORE_DIR}/platform/graphics/avfoundation/objc/SourceBufferPrivateAVFObjC.swift
        ${WEBCORE_DIR}/platform/graphics/avfoundation/objc/VideoTrackPrivateAVFObjC.swift
        ${WEBCORE_DIR}/platform/SwiftDelegateBox.swift
        ${WEBCORE_DIR}/platform/graphics/TrackPrivateClientSwiftAdapters.swift
        ${WEBCORE_DIR}/platform/graphics/avfoundation/AVAssetMIMETypeCache.swift
        ${WEBCORE_DIR}/platform/graphics/avfoundation/CDMInstanceFairPlayStreamingAVF.swift
        ${WEBCORE_DIR}/platform/graphics/avfoundation/FormatDescriptionCodecString.swift
        ${WEBCORE_DIR}/platform/graphics/avfoundation/ISOFairPlayStreamingPssh.swift
        ${WEBCORE_DIR}/platform/graphics/avfoundation/InbandTextTrackPrivateAVF.swift
        ${WEBCORE_DIR}/platform/graphics/avfoundation/MediaPlayerAVFoundationCore.swift
        ${WEBCORE_DIR}/platform/graphics/avfoundation/MediaPlayerPrivateAVFoundation.swift
        ${WEBCORE_DIR}/platform/graphics/avfoundation/QueuedVideoOutput.swift
        ${WEBCORE_DIR}/platform/graphics/avfoundation/VideoLayerManagerObjC.swift
        ${WEBCORE_DIR}/platform/graphics/avfoundation/VideoMediaSampleRenderer.swift
        ${WEBCORE_DIR}/platform/graphics/avfoundation/WebAVSampleBufferListener.swift
        ${WEBCORE_DIR}/platform/graphics/avfoundation/WebCoreAVFLoaderDelegate.swift
        ${WEBCORE_DIR}/platform/graphics/avfoundation/WebCoreAVFResourceLoader.swift
        ${WEBCORE_DIR}/platform/graphics/cocoa/AudioTrackPrivateWebM.swift
        ${WEBCORE_DIR}/platform/graphics/cocoa/CMUtilitiesBuilders.swift
        ${WEBCORE_DIR}/platform/graphics/cocoa/CMUtilitiesParsing.swift
        ${WEBCORE_DIR}/platform/graphics/cocoa/ISOBMFFPreParser.swift
        ${WEBCORE_DIR}/platform/graphics/cocoa/MediaPlayerPrivateWebM.swift
        ${WEBCORE_DIR}/platform/graphics/cocoa/SourceBufferParser.swift
        ${WEBCORE_DIR}/platform/graphics/cocoa/SourceBufferParserWebM.swift
        ${WEBCORE_DIR}/platform/graphics/cocoa/VideoTrackPrivateWebM.swift
        ${WEBCORE_DIR}/platform/graphics/cocoa/WebCoreDecompressionSession.swift
        ${WEBCORE_DIR}/platform/graphics/cocoa/WebCoreDecompressionSessionDecoderState.swift
        ${WEBCORE_DIR}/platform/graphics/cocoa/WebCoreDecompressionSessionQueueState.swift
        ${WEBCORE_DIR}/platform/graphics/cocoa/WebCoreDecompressionSessionSampleHandoff.swift
        ${WEBCORE_DIR}/platform/graphics/cocoa/WebCoreDecompressionSessionVideoToolboxSessionOwner.swift
        ${WEBCORE_DIR}/platform/graphics/cocoa/WebMAudioUtilitiesCocoa.swift
        ${WEBCORE_DIR}/platform/graphics/iso/ISOBoxes.swift
        ${WEBCORE_DIR}/platform/graphics/iso/ISOVTTCue.swift
        ${WEBCORE_DIR}/platform/media-parsers/AnnexB.swift
        ${WEBCORE_DIR}/platform/media-parsers/BitReader.swift
        ${WEBCORE_DIR}/platform/media-parsers/ByteCursor.swift
        ${WEBCORE_DIR}/platform/media-parsers/MutableSpanCopy.swift
        ${WEBCORE_DIR}/platform/media-parsers/WTFCompatParsing.swift
        ${WEBCORE_DIR}/platform/network/cocoa/RangeResponseGenerator.swift
        ${WEBCORE_DIR}/platform/network/cocoa/WebCoreNSURLSession.swift

        ${WEBCORE_DIR}/Modules/ShapeDetection/Implementation/Cocoa/ShapeDetectionFacade.swift
        ${WEBCORE_DIR}/Modules/ShapeDetection/Implementation/Cocoa/ShapeDetectionVision.swift
    )

    # Vision's import also brings the Compression overlay and libcompression, which WebCore doesn't use: keep them out of
    # its load commands, as WebCore.xcconfig does. Vision and CoreML are on WebCore_SOFT_LINKED_SWIFT_FRAMEWORKS below.
    webkit_target_add_swift_options(WebCore
        "-Xfrontend -disable-autolink-library -Xfrontend swiftCompression"
        "-Xfrontend -disable-autolink-library -Xfrontend compression"
    )
    # On the internal SDK, Vision's Swift interface reaches C++ headers in the SDK's private frameworks that throw,
    # which -fno-exceptions rejects outside system headers. Search those frameworks as system frameworks, as
    # WebCore.xcconfig's WK_SWIFT_SYSTEM_FRAMEWORK_FLAGS does.
    if (USE_APPLE_INTERNAL_SDK)
        webkit_target_add_swift_options(WebCore "-Xcc -iframework${CMAKE_OSX_SYSROOT}/System/Library/PrivateFrameworks")
    endif ()

    # Matches WebCore.xcconfig. C++ and Swift both test it, so set it for the whole target.
    webkit_target_compile_definitions(WebCore PRIVATE ENABLE_WEBCORE_SWIFT=1)

    # The Swift ports, as in WebCore.xcodeproj.
    target_sources(WebCore PRIVATE
        ${WEBCORE_DIR}/SIMDHelpers.swift
        ${WEBCORE_DIR}/SIMDHighBitMask.swift
        ${WEBCORE_DIR}/SIMDSaturatingSubtract.swift
        ${WEBCORE_DIR}/SIMDTableLookup.swift
        ${WEBCORE_DIR}/css/CSSSelectorBridge.swift
        ${WEBCORE_DIR}/css/CSSSelectorSwift.swift
        ${WEBCORE_DIR}/css/SelectorCheckerSwift.swift
        ${WEBCORE_DIR}/css/SelectorFilterSwift.swift
        ${WEBCORE_DIR}/css/CSSCounterStylesSwift.swift
        ${WEBCORE_DIR}/css/CSSMarkupSwift.swift
        ${WEBCORE_DIR}/css/CSSOMRulesSwift.swift
        ${WEBCORE_DIR}/css/CSSStylePropertiesSwift.swift
        ${WEBCORE_DIR}/css/ShorthandSerializerSwift.swift
        ${WEBCORE_DIR}/css/StylePropertiesSwift.swift
        ${WEBCORE_DIR}/css/CSSPrimitiveValueSwift.swift
        ${WEBCORE_DIR}/css/CSSUnitsSwift.swift
        ${WEBCORE_DIR}/css/CSSValueCoreSwift.swift
        ${WEBCORE_DIR}/css/deprecated-cssom/DeprecatedCSSOMValuesSwift.swift
        ${WEBCORE_DIR}/css/values/CSSValuesColorAndNumericSwift.swift
        ${WEBCORE_DIR}/css/values/primitives/CSSPrimitiveNumericUnitsSwift.swift
        ${WEBCORE_DIR}/platform/graphics/ColorMathAndGamutSwift.swift
        ${WEBCORE_DIR}/platform/graphics/ColorSerializationSwift.swift
        ${WEBCORE_DIR}/style/computed/StyleComputedValuesSwift.swift
        ${WEBCORE_DIR}/css/calc/CSSCalcEvaluation.swift
        ${WEBCORE_DIR}/css/calc/CSSCalcNode.swift
        ${WEBCORE_DIR}/css/calc/CSSCalcParser.swift
        ${WEBCORE_DIR}/css/calc/CSSCalcSerialization.swift
        ${WEBCORE_DIR}/css/calc/CSSCalcSimplification.swift
        ${WEBCORE_DIR}/css/calc/CSSCalcSwift.swift
        ${WEBCORE_DIR}/css/calc/StyleCalculationSwift.swift
        ${WEBCORE_DIR}/css/parser/CSSParserFastPathsSwift.swift
        ${WEBCORE_DIR}/css/parser/CSSParserAtRulesSwift.swift
        ${WEBCORE_DIR}/css/parser/CSSParserRulesSwift.swift
        ${WEBCORE_DIR}/css/parser/CSSParserSelectorSwift.swift
        ${WEBCORE_DIR}/css/parser/CSSParserSubstitutionSwift.swift
        ${WEBCORE_DIR}/css/parser/CSSParserSupportsSwift.swift
        ${WEBCORE_DIR}/css/parser/CSSParserSwift.swift
        ${WEBCORE_DIR}/css/parser/CSSParserSyntaxSwift.swift
        ${WEBCORE_DIR}/css/parser/CSSParserUnitSwift.swift
        ${WEBCORE_DIR}/css/parser/CSSPropertyConsumerSwift.swift
        ${WEBCORE_DIR}/css/parser/CSSPropertyConsumerSwiftAlignment.swift
        ${WEBCORE_DIR}/css/parser/CSSPropertyConsumerSwiftEffects.swift
        ${WEBCORE_DIR}/css/parser/CSSPropertyConsumerSwiftFonts.swift
        ${WEBCORE_DIR}/css/parser/CSSPropertyConsumerSwiftGrid.swift
        ${WEBCORE_DIR}/css/parser/CSSPropertyConsumerSwiftShapes.swift
        ${WEBCORE_DIR}/css/parser/CSSPropertyConsumerSwiftProperties.swift
        ${WEBCORE_DIR}/css/parser/CSSPropertyConsumerSwiftSmall.swift
        ${WEBCORE_DIR}/css/parser/CSSPropertyConsumerSwiftValues.swift
        ${WEBCORE_DIR}/css/parser/CSSPropertyParserDescriptors.swift
        ${WEBCORE_DIR}/css/parser/CSSPropertyParserRoot.swift
        ${WEBCORE_DIR}/css/parser/CSSPropertyParserShorthands.swift
        ${WEBCORE_DIR}/css/parser/CSSPropertyParserShorthandsBackgroundGrid.swift
        ${WEBCORE_DIR}/css/parser/CSSPropertyParserShorthandsBox.swift
        ${WEBCORE_DIR}/css/parser/CSSPropertyParserShorthandsFont.swift
        ${WEBCORE_DIR}/css/parser/CSSTokenizerSwift.swift
        ${WEBCORE_DIR}/css/query/ContainerQuerySwift.swift
        ${WEBCORE_DIR}/css/query/MediaQuerySwift.swift
        ${WEBCORE_DIR}/css/typedom/CSSColorPerceptualModels.swift
        ${WEBCORE_DIR}/css/typedom/CSSColorSRGBModels.swift
        ${WEBCORE_DIR}/css/typedom/CSSMathSerialize.swift
        ${WEBCORE_DIR}/css/typedom/CSSMathToSumValue.swift
        ${WEBCORE_DIR}/css/typedom/CSSMathUnaryClamp.swift
        ${WEBCORE_DIR}/css/typedom/CSSMathVariadic.swift
        ${WEBCORE_DIR}/css/typedom/CSSNumericArray.swift
        ${WEBCORE_DIR}/css/typedom/CSSNumericConversion.swift
        ${WEBCORE_DIR}/css/typedom/CSSNumericReify.swift
        ${WEBCORE_DIR}/css/typedom/CSSNumericType.swift
        ${WEBCORE_DIR}/css/typedom/CSSNumericValue.swift
        ${WEBCORE_DIR}/css/typedom/CSSNumericValueSwift.swift
        ${WEBCORE_DIR}/css/typedom/CSSOMColorCore.swift
        ${WEBCORE_DIR}/css/typedom/CSSStyleValueFactory.swift
        ${WEBCORE_DIR}/css/typedom/CSSStyleValueFactoryReify.swift
        ${WEBCORE_DIR}/css/typedom/CSSTransformBasic.swift
        ${WEBCORE_DIR}/css/typedom/CSSTransformMatrixSerialize.swift
        ${WEBCORE_DIR}/css/typedom/CSSTransformSkewPerspMatrix.swift
        ${WEBCORE_DIR}/css/typedom/CSSTransformValue.swift
        ${WEBCORE_DIR}/css/typedom/CSSTypedOMCoreValues.swift
        ${WEBCORE_DIR}/css/typedom/CSSTypedOMStringHelpers.swift
        ${WEBCORE_DIR}/css/typedom/CSSUnitValue.swift
        ${WEBCORE_DIR}/css/typedom/CSSUnitValuePropertyRange.swift
        ${WEBCORE_DIR}/css/typedom/CSSUnparsedAndVarValue.swift
        ${WEBCORE_DIR}/css/typedom/StylePropertyMapMutable.swift
        ${WEBCORE_DIR}/css/typedom/StylePropertyMapReadOnly.swift
        ${WEBCORE_DIR}/style/ElementRuleCollectorSwift.swift
        ${WEBCORE_DIR}/style/RuleFeatureSwift.swift
        ${WEBCORE_DIR}/style/RuleSetSwift.swift
        ${WEBCORE_DIR}/style/StyleInvalidationSwift.swift
        ${WEBCORE_DIR}/Modules/indexeddb/IDBCursor.swift
        ${WEBCORE_DIR}/Modules/indexeddb/IDBDatabase.swift
        ${WEBCORE_DIR}/Modules/indexeddb/IDBFactory.swift
        ${WEBCORE_DIR}/Modules/indexeddb/IDBIndex.swift
        ${WEBCORE_DIR}/Modules/indexeddb/IDBKey.swift
        ${WEBCORE_DIR}/Modules/indexeddb/IDBKeyPath.swift
        ${WEBCORE_DIR}/Modules/indexeddb/IDBObjectStore.swift
        ${WEBCORE_DIR}/Modules/indexeddb/IDBRequest.swift
        ${WEBCORE_DIR}/Modules/indexeddb/IDBTransaction.swift
        ${WEBCORE_DIR}/Modules/indexeddb/client/IDBConnectionProxy.swift
        ${WEBCORE_DIR}/Modules/indexeddb/client/IDBConnectionProxyRequestState.swift
        ${WEBCORE_DIR}/Modules/indexeddb/client/IDBConnectionProxyTransactionState.swift
        ${WEBCORE_DIR}/Modules/indexeddb/client/IDBConnectionToServer.swift
        ${WEBCORE_DIR}/Modules/indexeddb/server/IDBConnectionToClient.swift
        ${WEBCORE_DIR}/Modules/indexeddb/server/IDBSerialization.swift
        ${WEBCORE_DIR}/Modules/indexeddb/server/IDBServerBackingStore.swift
        ${WEBCORE_DIR}/Modules/indexeddb/server/IDBServerContainers.swift
        ${WEBCORE_DIR}/Modules/indexeddb/server/IDBServerCore.swift
        ${WEBCORE_DIR}/Modules/indexeddb/server/IDBServerRouter.swift
        ${WEBCORE_DIR}/Modules/indexeddb/server/IDBServerShared.swift
        ${WEBCORE_DIR}/Modules/indexeddb/server/MemoryIDBCursor.swift
        ${WEBCORE_DIR}/Modules/indexeddb/server/MemoryIDBDatabaseState.swift
        ${WEBCORE_DIR}/Modules/indexeddb/server/MemoryIDBIndex.swift
        ${WEBCORE_DIR}/Modules/indexeddb/server/MemoryIDBKey.swift
        ${WEBCORE_DIR}/Modules/indexeddb/server/MemoryIDBKeyTable.swift
        ${WEBCORE_DIR}/Modules/indexeddb/server/MemoryIDBObjectStore.swift
        ${WEBCORE_DIR}/Modules/indexeddb/server/MemoryIDBRecords.swift
        ${WEBCORE_DIR}/Modules/indexeddb/server/MemoryIDBTransaction.swift
        ${WEBCORE_DIR}/Modules/indexeddb/server/MemoryIndexValueStore.swift
        ${WEBCORE_DIR}/Modules/indexeddb/server/ServerOpenDBRequest.swift
        ${WEBCORE_DIR}/Modules/indexeddb/server/SQLiteIDBStore.swift
        ${WEBCORE_DIR}/Modules/indexeddb/server/SQLiteIDBStoreCursor.swift
        ${WEBCORE_DIR}/Modules/indexeddb/server/SQLiteIDBStoreTransaction.swift
        ${WEBCORE_DIR}/Modules/indexeddb/server/SwiftIDBServer.swift
        ${WEBCORE_DIR}/Modules/indexeddb/server/SwiftIDBStore.swift
        ${WEBCORE_DIR}/Modules/indexeddb/server/UniqueIDBDatabase+Operations.swift
        ${WEBCORE_DIR}/Modules/indexeddb/server/UniqueIDBDatabase+SizeEstimation.swift
        ${WEBCORE_DIR}/Modules/indexeddb/server/UniqueIDBDatabase.swift
        ${WEBCORE_DIR}/Modules/indexeddb/server/UniqueIDBDatabaseConnection.swift
        ${WEBCORE_DIR}/Modules/indexeddb/server/UniqueIDBDatabaseTransaction.swift
        ${WEBCORE_DIR}/dom/TextEncodingDOM.swift
        ${WEBCORE_DIR}/html/parser/HTMLConstructionSite.swift
        ${WEBCORE_DIR}/html/parser/HTMLElementStack.swift
        ${WEBCORE_DIR}/html/parser/HTMLEntityParser.swift
        ${WEBCORE_DIR}/html/parser/HTMLFastPathParser.swift
        ${WEBCORE_DIR}/html/parser/HTMLPreloadScanner.swift
        ${WEBCORE_DIR}/html/parser/HTMLTokenizer.swift
        ${WEBCORE_DIR}/html/parser/HTMLTreeBuilder.swift
        ${WEBCORE_DIR}/loader/TextResourceDecoder.swift
        ${WEBCORE_DIR}/page/scrolling/mac/MacScrollerImpState.swift
        ${WEBCORE_DIR}/page/scrolling/mac/ScrollerPairMac.swift
        ${WEBCORE_DIR}/page/scrolling/mac/ScrollingTreeScrollingNodeDelegateMac.swift
        ${WEBCORE_DIR}/page/scrolling/mac/ScrollingTreeScrollingNodeMac.swift
        ${WEBCORE_DIR}/platform/KeyboardScrollingAnimator.swift
        ${WEBCORE_DIR}/platform/LayoutUnit+Comparable.swift
        ${WEBCORE_DIR}/platform/ScrollAnimator.swift
        ${WEBCORE_DIR}/platform/ScrollAnimatorScrollPhysicsClient.swift
        ${WEBCORE_DIR}/platform/ScrollPhysicsAnimations.swift
        ${WEBCORE_DIR}/platform/ScrollPhysicsClientProtocol.swift
        ${WEBCORE_DIR}/platform/ScrollPhysicsController.swift
        ${WEBCORE_DIR}/platform/ScrollPhysicsGeometry.swift
        ${WEBCORE_DIR}/platform/ScrollSnapAnimationState.swift
        ${WEBCORE_DIR}/platform/ScrollView.swift
        ${WEBCORE_DIR}/platform/Scrollbar.swift
        ${WEBCORE_DIR}/platform/ScrollbarThemeComposite.swift
        ${WEBCORE_DIR}/platform/ScrollableArea.swift
        ${WEBCORE_DIR}/platform/StyleAppearance.swift
        ${WEBCORE_DIR}/platform/Theme.swift
        ${WEBCORE_DIR}/platform/ThemeTypes.swift
        ${WEBCORE_DIR}/platform/graphics/controls/ControlPart.swift
        ${WEBCORE_DIR}/platform/graphics/controls/ControlStyle.swift
        ${WEBCORE_DIR}/platform/graphics/controls/SliderTrackPart.swift
        ${WEBCORE_DIR}/platform/graphics/transforms/TransformationMatrix.swift
        ${WEBCORE_DIR}/platform/sql/SQLiteFileSystem.swift
        ${WEBCORE_DIR}/platform/sql/SwiftSQLiteDatabase.swift
        ${WEBCORE_DIR}/platform/sql/SwiftSQLiteStatement.swift
        ${WEBCORE_DIR}/platform/sql/SwiftSQLiteTransaction.swift
        ${WEBCORE_DIR}/rendering/RenderAttachment.swift
        ${WEBCORE_DIR}/rendering/RenderButton.swift
        ${WEBCORE_DIR}/rendering/RenderFileUploadControl.swift
        ${WEBCORE_DIR}/rendering/RenderListBox.swift
        ${WEBCORE_DIR}/rendering/RenderMenuList.swift
        ${WEBCORE_DIR}/rendering/RenderMeter.swift
        ${WEBCORE_DIR}/rendering/RenderSlider.swift
        ${WEBCORE_DIR}/rendering/RenderTextControlSingleLine.swift
        ${WEBCORE_DIR}/rendering/RenderTheme+Adjust.swift
        ${WEBCORE_DIR}/rendering/RenderTheme+Paint.swift
        ${WEBCORE_DIR}/rendering/RenderTheme+States.swift
        ${WEBCORE_DIR}/rendering/RenderTheme.swift
        ${WEBCORE_DIR}/style/values/transforms/StyleTransformFunctionSwift.swift
        ${WEBCORE_DIR}/style/values/transforms/StyleTransformListSwift.swift
        ${WEBCORE_DIR}/workers/service/server/SWRegistrationDatabase.swift
        ${WEBCORE_DIR}/platform/mac/ScrollbarsControllerMac.swift
        ${WEBCORE_DIR}/platform/mac/ScrollbarThemeMac.swift
        ${WEBCORE_DIR}/platform/cocoa/ThemeCocoa.swift
        ${WEBCORE_DIR}/platform/graphics/cocoa/controls/ApplePayButtonCocoa.swift
        ${WEBCORE_DIR}/platform/graphics/mac/controls/PlatformControlMac.swift
        ${WEBCORE_DIR}/platform/mac/ThemeMac.swift
        ${WEBCORE_DIR}/rendering/cocoa/RenderThemeCocoa.swift
        ${WEBCORE_DIR}/rendering/mac/RenderThemeMac.swift
        ${WebCore_DERIVED_SOURCES_DIR}/CSSPropertyParsingSwift.swift
    )
    target_sources(WebCore PRIVATE
        ${WEBCORE_DIR}/page/scrolling/AsyncScrollingCoordinator.swift
        ${WEBCORE_DIR}/page/scrolling/ScrollingCoordinator.swift
        ${WEBCORE_DIR}/page/scrolling/ScrollLatchingController.swift
        ${WEBCORE_DIR}/page/scrolling/ScrollAnchoringController.swift
        ${WEBCORE_DIR}/page/scrolling/ScrollingStateFixedNode.swift
        ${WEBCORE_DIR}/page/scrolling/ScrollingStateFrameHostingNode.swift
        ${WEBCORE_DIR}/page/scrolling/ScrollingStateFrameScrollingNode.swift
        ${WEBCORE_DIR}/page/scrolling/ScrollingStateNode.swift
        ${WEBCORE_DIR}/page/scrolling/ScrollingStateOverflowScrollProxyNode.swift
        ${WEBCORE_DIR}/page/scrolling/ScrollingStateOverflowScrollingNode.swift
        ${WEBCORE_DIR}/page/scrolling/ScrollingStatePluginHostingNode.swift
        ${WEBCORE_DIR}/page/scrolling/ScrollingStatePluginScrollingNode.swift
        ${WEBCORE_DIR}/page/scrolling/ScrollingStatePositionedNode.swift
        ${WEBCORE_DIR}/page/scrolling/ScrollingStateScrollingNode.swift
        ${WEBCORE_DIR}/page/scrolling/ScrollingStateStickyNode.swift
        ${WEBCORE_DIR}/page/scrolling/ScrollingStateTree.swift
        ${WEBCORE_DIR}/page/scrolling/ScrollingTree.swift
        ${WEBCORE_DIR}/page/scrolling/ScrollingTreeFixedNode.swift
        ${WEBCORE_DIR}/page/scrolling/ScrollingTreeFrameHostingNode.swift
        ${WEBCORE_DIR}/page/scrolling/ScrollingTreeFrameScrollingNode.swift
        ${WEBCORE_DIR}/page/scrolling/ScrollingTreeLatchingController.swift
        ${WEBCORE_DIR}/page/scrolling/ScrollingTreeNode.swift
        ${WEBCORE_DIR}/page/scrolling/ScrollingTreeOverflowScrollProxyNode.swift
        ${WEBCORE_DIR}/page/scrolling/ScrollingTreePluginHostingNode.swift
        ${WEBCORE_DIR}/page/scrolling/ScrollingTreePositionedNode.swift
        ${WEBCORE_DIR}/page/scrolling/ScrollingTreeScrollingNode.swift
        ${WEBCORE_DIR}/page/scrolling/ScrollingTreeStickyNode.swift
        ${WEBCORE_DIR}/page/scrolling/ThreadedScrollingCoordinator.swift
        ${WEBCORE_DIR}/page/scrolling/ThreadedScrollingTree.swift
        ${WEBCORE_DIR}/page/scrolling/ThreadedScrollingTreeScrollingNodeDelegate.swift
    )

    # The Swift port of ImageDecoderCG, as in WebCore.xcodeproj.
    target_sources(WebCore PRIVATE
        ${WEBCORE_DIR}/platform/cf/SafeCFNumber.swift
        ${WEBCORE_DIR}/platform/graphics/ImageDecoding.swift
        ${WEBCORE_DIR}/platform/graphics/cg/ImageDecoderCG.swift
        ${WEBCORE_DIR}/platform/graphics/cg/ImageDecodingCG.swift
    )

    # HTML microsyntaxes in Swift.
    target_sources(WebCore PRIVATE
        ${WEBCORE_DIR}/html/parser/HTMLMetaCharsetParser.swift
        ${WEBCORE_DIR}/html/parser/HTMLMicrosyntaxCodeUnit.swift
        ${WEBCORE_DIR}/html/parser/HTMLParserIdioms.swift
        ${WEBCORE_DIR}/html/parser/HTMLSrcsetParser.swift
        ${WEBCORE_DIR}/platform/DateComponents.swift
    )
    target_sources(WebCore PRIVATE
        ${WEBCORE_DIR}/Modules/fetch/FetchHeaders.swift
        ${WEBCORE_DIR}/dom/SecurityContext.swift
        ${WEBCORE_DIR}/html/PermissionsPolicy.swift
        ${WEBCORE_DIR}/loader/CrossOriginAccessControl.swift
        ${WEBCORE_DIR}/loader/CrossOriginEmbedderPolicy.swift
        ${WEBCORE_DIR}/loader/CrossOriginOpenerPolicy.swift
        ${WEBCORE_DIR}/loader/CrossOriginPreflightResultCache.swift
        ${WEBCORE_DIR}/loader/DocumentIsolationPolicy.swift
        ${WEBCORE_DIR}/loader/IntegrityPolicy.swift
        ${WEBCORE_DIR}/loader/OriginAgentClusterPolicy.swift
        ${WEBCORE_DIR}/loader/ResourceCryptographicDigest.swift
        ${WEBCORE_DIR}/loader/SubresourceIntegrity.swift
        ${WEBCORE_DIR}/page/SecurityPolicy.swift
        ${WEBCORE_DIR}/platform/network/ResourceResponseBase.swift
        ${WEBCORE_DIR}/platform/network/TimingAllowOrigin.swift
    )

    webkit_target_add_swift_options(WebCore
        "-library-level spi"
        # WebCore.xcconfig's OTHER_SWIFT_FLAGS and SWIFT_TREAT_WARNINGS_AS_ERRORS, with its -O2 for the imported C++
        # outside Debug only.
        "-Xcc -fno-exceptions"
        "-Xcc -fignore-exceptions"
        "$<$<AND:$<COMPILE_LANGUAGE:Swift>,$<NOT:$<CONFIG:Debug>>>:SHELL:-Xcc -O2>"
        "-Xllvm -enable-dfa-jump-thread"
        "-Xllvm -sil-disable-pass=array-property-opt"
        "-enable-experimental-feature BuiltinModule"
        "-enable-experimental-feature AddressableParameters"
        "-enable-experimental-feature CxxImplementation"
        "-Werror DeprecatedDeclaration"
        "-Werror SendableClosureCaptures"
        -warnings-as-errors
        # See the FIXME on UnusedImportAccess in WebKitSwiftFlags.cmake.
        "-Wwarning UnusedImportAccess"
    )
    if (WTF_CPU_X86_64)
        webkit_target_add_swift_options(WebCore "-D HAVE_SSSE3")
    endif ()
    # The scroll physics' Swift is compiled under the conditions of the C++ it replaced, which PlatformEnableCocoa.h
    # sets on every Apple port.
    webkit_target_add_swift_options(WebCore "-D ENABLE_ASYNC_SCROLLING" "-D ENABLE_KINETIC_SCROLLING")
    # The scrolling thread, which PlatformEnableCocoa.h turns on for PLATFORM(MAC), as WebCore.xcconfig's
    # platform-enabled-swift-args.resp gives it.
    if (NOT WEBKIT_SDK_IS_IOS_FAMILY)
        webkit_target_add_swift_options(WebCore "-D ENABLE_SCROLLING_THREAD")
    endif ()
    if (NOT WEBKIT_SDK_IS_TVOS AND NOT WEBKIT_SDK_IS_WATCHOS)
        webkit_target_add_swift_options(WebCore "-D ENABLE_WHEEL_EVENT_REGIONS" "-D HAVE_SUPPORT_HDR_DISPLAY")
    endif ()
    if (WEBKIT_SDK_IS_IOS_FAMILY)
        webkit_target_add_swift_options(WebCore "-D ENABLE_TOUCH_ACTION_REGIONS" "-D ENABLE_TOUCH_EVENT_REGIONS")
    endif ()
    if (WEBKIT_SDK_IS_IOS OR WEBKIT_SDK_IS_XROS)
        webkit_target_add_swift_options(WebCore "-D ENABLE_EDITABLE_REGION" "-D USE_SYSTEM_PREVIEW")
    endif ()
    if (WEBKIT_SDK_IS_XROS)
        webkit_target_add_swift_options(WebCore "-D ENABLE_INTERACTION_REGIONS_IN_EVENT_REGION" "-D HAVE_CORE_ANIMATION_SEPARATED_LAYERS")
        if (ENABLE_MODEL_ELEMENT)
            webkit_target_add_swift_options(WebCore "-D ENABLE_MODEL_PROCESS")
        endif ()
    endif ()
    if (ENABLE_GPU_PROCESS_SPATIAL_PORTAL OR ENABLE_SPATIAL_PORTAL)
        webkit_target_add_swift_options(WebCore "-D ENABLE_SPATIAL_PORTAL")
    endif ()
    # WebCore soft-links these frameworks, so its Swift doesn't autolink them or their overlays, and a stray use of
    # their symbols fails the link. As WebCore.xcconfig's WK_SOFT_LINKED_FRAMEWORKS_SWIFT_FLAGS. The check at the end of
    # this file keeps the list complete for direct imports; MediaToolbox and VideoToolbox come through the C++ modules,
    # CoreML through Vision's.
    set(WebCore_SOFT_LINKED_SWIFT_FRAMEWORKS
        AVFAudio AVFoundation AudioToolbox AudioToolboxCore CoreML CoreMedia MediaToolbox ScreenCaptureKit Vision VideoToolbox)
    foreach (_framework IN LISTS WebCore_SOFT_LINKED_SWIFT_FRAMEWORKS)
        webkit_target_add_swift_options(WebCore
            "-Xfrontend -disable-autolink-framework -Xfrontend ${_framework}"
            "-Xfrontend -disable-autolink-library -Xfrontend swift${_framework}"
        )
    endforeach ()

    # Its Swift reaches their symbols through accessors generated with the target's SDK from PAL's SOFT_LINK
    # declarations, for the symbols that platform/cocoa/SoftLinkAccessors.in lists. The SDK's declarations are read in
    # C++ interop mode, as WebCore's Swift imports them.
    set(WebCore_SOFT_LINK_ACCESSOR_FRAMEWORKS AVFAudio AVFoundation AudioToolbox CoreML CoreMedia ScreenCaptureKit VideoToolbox Vision)
    set(_soft_link_accessors_dir ${WebCore_DERIVED_SOURCES_DIR}/SoftLinkAccessors)
    set(_soft_link_pal_headers
        ${PAL_DIR}/pal/cf/AudioToolboxSoftLink.h
        ${PAL_DIR}/pal/cf/CoreMediaSoftLink.h
        ${PAL_DIR}/pal/cocoa/AVFAudioSoftLink.h
        ${PAL_DIR}/pal/cocoa/AVFoundationSoftLink.h
        ${PAL_DIR}/pal/cocoa/CoreMLSoftLink.h
        ${PAL_DIR}/pal/cocoa/VisionSoftLink.h
        ${PAL_DIR}/pal/mac/ScreenCaptureKitSoftLink.h
        ${WEBCORE_DIR}/platform/cocoa/VideoToolboxSoftLink.h
    )
    # The clients of WebCore's Swift module load the modules it imports, and search this directory for WebCore's.
    set(_soft_link_accessors_types
        ${CMAKE_CURRENT_BINARY_DIR}/PALSoftLinkTypes/module.modulemap
        ${CMAKE_CURRENT_BINARY_DIR}/PALSoftLinkTypes/PALSoftLinkTypes.h
    )
    set(_soft_link_accessors_sources "")
    set(_soft_link_accessors_arguments "")
    foreach (_framework IN LISTS WebCore_SOFT_LINK_ACCESSOR_FRAMEWORKS)
        list(APPEND _soft_link_accessors_sources ${_soft_link_accessors_dir}/${_framework}SoftLinkAccessors.swift)
        list(APPEND _soft_link_accessors_arguments --framework ${_framework})
    endforeach ()
    set(_soft_link_pal_sources "")
    foreach (_header IN LISTS _soft_link_pal_headers)
        list(APPEND _soft_link_accessors_arguments --pal-header ${_header})
        string(REGEX REPLACE "\\.h$" "" _stem "${_header}")
        foreach (_extension IN ITEMS .cpp .mm)
            if (EXISTS "${_stem}${_extension}")
                list(APPEND _soft_link_pal_sources "${_stem}${_extension}")
            endif ()
        endforeach ()
    endforeach ()
    # Use the one beside the Swift compiler being built with: another toolchain's prints the SDK's C pointer
    # typealiases differently (@unsafe), and the generator marks its accessors unsafe from that.
    file(REAL_PATH "${ORIGINAL_Swift_COMPILER}/.." _swift_compiler_dir)
    if (EXISTS "${_swift_compiler_dir}/swift-synthesize-interface")
        set(_swift_synthesize_interface "${_swift_compiler_dir}/swift-synthesize-interface")
    endif ()
    WEBKIT_RESOLVE_TOOL(_swift_synthesize_interface swift-synthesize-interface)
    set(_soft_link_synthesize_arguments
        --synthesize-argument=-cxx-interoperability-mode=default --synthesize-argument=-Xcc --synthesize-argument=-std=c++2b)
    if (USE_APPLE_INTERNAL_SDK)
        list(APPEND _soft_link_synthesize_arguments
            --synthesize-argument=-F${CMAKE_OSX_SYSROOT}/System/Library/PrivateFrameworks
            --synthesize-argument=-Xcc --synthesize-argument=-iframework${CMAKE_OSX_SYSROOT}/System/Library/PrivateFrameworks)
    endif ()
    add_custom_command(
        OUTPUT ${_soft_link_accessors_sources} ${_soft_link_accessors_types}
        MAIN_DEPENDENCY ${WEBCORE_DIR}/platform/cocoa/SoftLinkAccessors.in
        DEPENDS ${WEBCORE_DIR}/Scripts/generate-soft-link-accessors.py ${_soft_link_pal_headers} ${_soft_link_pal_sources}
        COMMAND ${PYTHON_EXECUTABLE} ${WEBCORE_DIR}/Scripts/generate-soft-link-accessors.py
            --manifest ${WEBCORE_DIR}/platform/cocoa/SoftLinkAccessors.in ${_soft_link_accessors_arguments}
            --output-dir ${_soft_link_accessors_dir} --types-output-dir ${CMAKE_CURRENT_BINARY_DIR}
            --sdk ${CMAKE_OSX_SYSROOT} --target ${CMAKE_Swift_COMPILER_TARGET}
            --synthesize-interface ${_swift_synthesize_interface} ${_soft_link_synthesize_arguments}
        VERBATIM)
    target_sources(WebCore PRIVATE ${_soft_link_accessors_sources})
    webkit_target_add_swift_options(WebCore "-I ${CMAKE_CURRENT_BINARY_DIR}/PALSoftLinkTypes")
    # Apple CMake's JavaScriptCore.framework/Headers has headers that JavaScriptCore.h doesn't include.
    webkit_target_add_swift_options(WebCore "-Xcc -Wno-incomplete-umbrella")
    # WTF's Swift module (its CxxCompletionHandler protocol, which CompletionHandler.h conforms to on Apple).
    if (APPLE AND SWIFT_REQUIRED)
        webkit_target_add_swift_options(WebCore "-I${CMAKE_BINARY_DIR}/Source/WTF/wtf")
    endif ()
    # The internal SDK's TCC module warns that an attribute on libc++'s div() follows its definition.
    if (USE_APPLE_INTERNAL_SDK)
        webkit_target_add_swift_options(WebCore "-Xcc -Wno-ignored-attributes")
    endif ()

    # With the internal SDK, clang adds -fno-builtin-calloc and -fno-builtin-stpcpy to every compile, the importer's
    # included, and LLVM inlines a function only into a caller with the same no-builtin attributes: give them to
    # Swift's functions too, so the C++ inline functions they call can be inlined.
    if (USE_APPLE_INTERNAL_SDK)
        webkit_target_add_swift_options(WebCore
            "-Xcc -Xclang -Xcc -default-function-attr -Xcc -Xclang -Xcc no-builtin-calloc"
            "-Xcc -Xclang -Xcc -default-function-attr -Xcc -Xclang -Xcc no-builtin-stpcpy"
        )
    endif ()

    # C++ sources that include WebCoreSwift-Generated.h.
    list(APPEND WebCore_SWIFT_INTEROP_SOURCES ${_webcore_swift_interop_sources_all_ports}
        ${_webcore_swift_interop_sources_apple})

    # Whole-module optimization outside Debug, as for WebGPU.
    WEBKIT_SWIFT_WHOLE_MODULE_OUTSIDE_DEBUG(WebCore)

    # As in WebCore.xcconfig, keep the Swift "Cxx" module's symbols private (rdar://139232237, rdar://165050676).
    target_link_options(WebCore PRIVATE "LINKER:-unexported_symbol,_$s*3Cxx*")

    # The HTML microsyntaxes' C++ sources that include WebCoreSwift-Generated.h.
    list(APPEND WebCore_SWIFT_INTEROP_SOURCES ${WebCore_HTML_MICROSYNTAXES_SWIFT_INTEROP_SOURCES})
    # The security policies' C++ sources that include WebCoreSwift-Generated.h.
    list(APPEND WebCore_SWIFT_INTEROP_SOURCES ${WebCore_SECURITY_POLICIES_SWIFT_INTEROP_SOURCES})

    target_sources(WebCore PRIVATE
        ${WEBCORE_DIR}/page/csp/ContentSecurityPolicyDirective.swift
        ${WEBCORE_DIR}/page/csp/ContentSecurityPolicyDirectiveList.swift
        ${WEBCORE_DIR}/page/csp/ContentSecurityPolicyDirectiveListVector.swift
        ${WEBCORE_DIR}/page/csp/ContentSecurityPolicyDirectiveNames.swift
        ${WEBCORE_DIR}/page/csp/ContentSecurityPolicyMediaListDirective.swift
        ${WEBCORE_DIR}/page/csp/ContentSecurityPolicySource.swift
        ${WEBCORE_DIR}/page/csp/ContentSecurityPolicySourceList.swift
        ${WEBCORE_DIR}/page/csp/ContentSecurityPolicySourceStore.swift
        ${WEBCORE_DIR}/page/csp/ContentSecurityPolicyTrustedTypesDirective.swift
    )
    list(APPEND WebCore_SWIFT_INTEROP_SOURCES page/csp/ContentSecurityPolicy.cpp)

    # The WebAuthn Swift, as in WebCore.xcodeproj.
    if (ENABLE_WEB_AUTHN)
        target_sources(WebCore PRIVATE
            ${WEBCORE_DIR}/Modules/credentialmanagement/CredentialsContainer.swift
            ${WEBCORE_DIR}/Modules/webauthn/AuthenticationExtensionsClientCBOR.swift
            ${WEBCORE_DIR}/Modules/webauthn/AuthenticatorAttestationResponse.swift
            ${WEBCORE_DIR}/Modules/webauthn/AuthenticatorCoordinatorValidation.swift
            ${WEBCORE_DIR}/Modules/webauthn/AuthenticatorResponse.swift
            ${WEBCORE_DIR}/Modules/webauthn/PublicKeyCredential.swift
            ${WEBCORE_DIR}/Modules/webauthn/WebAuthenticationUtils.swift
            ${WEBCORE_DIR}/Modules/webauthn/WebAuthnConversions.swift
            ${WEBCORE_DIR}/Modules/webauthn/WellKnownOriginList.swift
            ${WEBCORE_DIR}/Modules/webauthn/apdu/WebAuthnApdu.swift
            ${WEBCORE_DIR}/Modules/webauthn/cbor/WebAuthnCBOR.swift
            ${WEBCORE_DIR}/Modules/webauthn/cbor/WebAuthnCBORCanonical.swift
            ${WEBCORE_DIR}/Modules/webauthn/fido/FidoConstants.swift
            ${WEBCORE_DIR}/Modules/webauthn/fido/WebAuthnCtapRequests.swift
            ${WEBCORE_DIR}/Modules/webauthn/fido/WebAuthnCtapResponses.swift
            ${WEBCORE_DIR}/Modules/webauthn/fido/WebAuthnHid.swift
            ${WEBCORE_DIR}/Modules/webauthn/fido/WebAuthnPin.swift
            ${WEBCORE_DIR}/Modules/webauthn/fido/WebAuthnU2f.swift
        )
        # SourcesCMakeCocoa.txt lists these outside the unified sources, so they stay in WebCore_SOURCES.
        list(REMOVE_ITEM WebCore_SOURCES ${_webcore_webauthn_swift_interop_sources})
        list(APPEND WebCore_SWIFT_INTEROP_SOURCES ${_webcore_webauthn_swift_interop_sources})
    endif ()

    WEBKIT_SETUP_SWIFT_AND_GENERATE_SWIFT_CPP_INTEROP_HEADER(WebCore WebCore
        "${WebCore_PRIVATE_HEADERS_DIR}"
        "WebCoreSwift-Generated.h")

    # The pure Swift value types, in WebCore.framework, which WebCoreEME, WebCore's Swift and WebKit's Swift import.
    # Each of these archives is linked whole: without that the linker drops archive members that hold only types and
    # conformances. Listed once, since ld64.lld loads an archive named both by -force_load and on the link line twice.
    add_subdirectory(platform/swift/support)
    target_link_libraries(WebCore PRIVATE "$<LINK_LIBRARY:WHOLE_ARCHIVE,WebCoreSwiftSupport>")
    webkit_target_add_swift_options(WebCore "-I${WebCoreSwiftSupport_SWIFT_MODULE_DIR}")
    add_dependencies(WebCore_SwiftGeneratedDeps WebCoreSwiftSupport)

    # The encrypted media Swift module, in WebCore.framework, which WebCore's Swift and WebKit's Swift import, linked
    # whole.
    add_subdirectory(platform/encryptedmedia/swift)
    target_link_libraries(WebCore PRIVATE "$<LINK_LIBRARY:WHOLE_ARCHIVE,WebCoreEME>")
    webkit_target_add_swift_options(WebCore
        "-I${WebCoreEME_SWIFT_MODULE_DIR}"
        "-Xcc -I${WebCoreEME_INTEROP_MODULE_DIR}")
    add_dependencies(WebCore_SwiftGeneratedDeps WebCoreEME)

    if (ENABLE_WEBGL)
        # The WebGL island's Swift module, in WebCore.framework, linked whole.
        add_subdirectory(platform/graphics/angle/swift)
        target_link_libraries(WebCore PRIVATE "$<LINK_LIBRARY:WHOLE_ARCHIVE,WebCoreWebGL>")
        # The shared WebGL Swift sources, and GraphicsContextGLCocoa's surface members.
        target_sources(WebCore PRIVATE
            ${_webcore_webgl_swift_sources}
            ${WEBCORE_DIR}/platform/graphics/cocoa/GraphicsContextGLCocoa.swift
            ${WEBCORE_DIR}/platform/graphics/cocoa/WebProcessGraphicsContextGLCocoa.swift)
        webkit_target_add_swift_options(WebCore
            "-I${WebCoreWebGL_SWIFT_MODULE_DIR}"
            "-Xcc -I${WebCoreWebGL_INTEROP_MODULE_DIR}")
        add_dependencies(WebCore_SwiftGeneratedDeps WebCoreWebGL)
    endif ()
else ()
    # The Swift sources the WebCore Xcode project compiles, with WebCore.xcconfig's Swift settings.
    # SwiftStub.swift is left out: it imports Foundation, and these Swift sources already emit symbols.
    target_sources(WebCore PRIVATE
        ${WEBCORE_DIR}/SIMDHelpers.swift
        ${WEBCORE_DIR}/SIMDHighBitMask.swift
        ${WEBCORE_DIR}/SIMDSaturatingSubtract.swift
        ${WEBCORE_DIR}/SIMDTableLookup.swift
        ${WEBCORE_DIR}/css/CSSSelectorBridge.swift
        ${WEBCORE_DIR}/css/CSSSelectorSwift.swift
        ${WEBCORE_DIR}/css/SelectorCheckerSwift.swift
        ${WEBCORE_DIR}/css/SelectorFilterSwift.swift
        ${WEBCORE_DIR}/css/CSSCounterStylesSwift.swift
        ${WEBCORE_DIR}/css/CSSMarkupSwift.swift
        ${WEBCORE_DIR}/css/CSSOMRulesSwift.swift
        ${WEBCORE_DIR}/css/CSSStylePropertiesSwift.swift
        ${WEBCORE_DIR}/css/ShorthandSerializerSwift.swift
        ${WEBCORE_DIR}/css/StylePropertiesSwift.swift
        ${WEBCORE_DIR}/css/CSSPrimitiveValueSwift.swift
        ${WEBCORE_DIR}/css/CSSUnitsSwift.swift
        ${WEBCORE_DIR}/css/CSSValueCoreSwift.swift
        ${WEBCORE_DIR}/css/deprecated-cssom/DeprecatedCSSOMValuesSwift.swift
        ${WEBCORE_DIR}/css/values/CSSValuesColorAndNumericSwift.swift
        ${WEBCORE_DIR}/css/values/primitives/CSSPrimitiveNumericUnitsSwift.swift
        ${WEBCORE_DIR}/platform/graphics/ColorMathAndGamutSwift.swift
        ${WEBCORE_DIR}/platform/graphics/ColorSerializationSwift.swift
        ${WEBCORE_DIR}/style/computed/StyleComputedValuesSwift.swift
        ${WEBCORE_DIR}/css/calc/CSSCalcEvaluation.swift
        ${WEBCORE_DIR}/css/calc/CSSCalcNode.swift
        ${WEBCORE_DIR}/css/calc/CSSCalcParser.swift
        ${WEBCORE_DIR}/css/calc/CSSCalcSerialization.swift
        ${WEBCORE_DIR}/css/calc/CSSCalcSimplification.swift
        ${WEBCORE_DIR}/css/calc/CSSCalcSwift.swift
        ${WEBCORE_DIR}/css/calc/StyleCalculationSwift.swift
        ${WEBCORE_DIR}/css/parser/CSSParserFastPathsSwift.swift
        ${WEBCORE_DIR}/css/parser/CSSParserAtRulesSwift.swift
        ${WEBCORE_DIR}/css/parser/CSSParserRulesSwift.swift
        ${WEBCORE_DIR}/css/parser/CSSParserSelectorSwift.swift
        ${WEBCORE_DIR}/css/parser/CSSParserSubstitutionSwift.swift
        ${WEBCORE_DIR}/css/parser/CSSParserSupportsSwift.swift
        ${WEBCORE_DIR}/css/parser/CSSParserSwift.swift
        ${WEBCORE_DIR}/css/parser/CSSParserSyntaxSwift.swift
        ${WEBCORE_DIR}/css/parser/CSSParserUnitSwift.swift
        ${WEBCORE_DIR}/css/parser/CSSPropertyConsumerSwift.swift
        ${WEBCORE_DIR}/css/parser/CSSPropertyConsumerSwiftAlignment.swift
        ${WEBCORE_DIR}/css/parser/CSSPropertyConsumerSwiftEffects.swift
        ${WEBCORE_DIR}/css/parser/CSSPropertyConsumerSwiftFonts.swift
        ${WEBCORE_DIR}/css/parser/CSSPropertyConsumerSwiftGrid.swift
        ${WEBCORE_DIR}/css/parser/CSSPropertyConsumerSwiftShapes.swift
        ${WEBCORE_DIR}/css/parser/CSSPropertyConsumerSwiftProperties.swift
        ${WEBCORE_DIR}/css/parser/CSSPropertyConsumerSwiftSmall.swift
        ${WEBCORE_DIR}/css/parser/CSSPropertyConsumerSwiftValues.swift
        ${WEBCORE_DIR}/css/parser/CSSPropertyParserDescriptors.swift
        ${WEBCORE_DIR}/css/parser/CSSPropertyParserRoot.swift
        ${WEBCORE_DIR}/css/parser/CSSPropertyParserShorthands.swift
        ${WEBCORE_DIR}/css/parser/CSSPropertyParserShorthandsBackgroundGrid.swift
        ${WEBCORE_DIR}/css/parser/CSSPropertyParserShorthandsBox.swift
        ${WEBCORE_DIR}/css/parser/CSSPropertyParserShorthandsFont.swift
        ${WEBCORE_DIR}/css/parser/CSSTokenizerSwift.swift
        ${WEBCORE_DIR}/css/query/ContainerQuerySwift.swift
        ${WEBCORE_DIR}/css/query/MediaQuerySwift.swift
        ${WEBCORE_DIR}/css/typedom/CSSColorPerceptualModels.swift
        ${WEBCORE_DIR}/css/typedom/CSSColorSRGBModels.swift
        ${WEBCORE_DIR}/css/typedom/CSSMathSerialize.swift
        ${WEBCORE_DIR}/css/typedom/CSSMathToSumValue.swift
        ${WEBCORE_DIR}/css/typedom/CSSMathUnaryClamp.swift
        ${WEBCORE_DIR}/css/typedom/CSSMathVariadic.swift
        ${WEBCORE_DIR}/css/typedom/CSSNumericArray.swift
        ${WEBCORE_DIR}/css/typedom/CSSNumericConversion.swift
        ${WEBCORE_DIR}/css/typedom/CSSNumericReify.swift
        ${WEBCORE_DIR}/css/typedom/CSSNumericType.swift
        ${WEBCORE_DIR}/css/typedom/CSSNumericValue.swift
        ${WEBCORE_DIR}/css/typedom/CSSNumericValueSwift.swift
        ${WEBCORE_DIR}/css/typedom/CSSOMColorCore.swift
        ${WEBCORE_DIR}/css/typedom/CSSStyleValueFactory.swift
        ${WEBCORE_DIR}/css/typedom/CSSStyleValueFactoryReify.swift
        ${WEBCORE_DIR}/css/typedom/CSSTransformBasic.swift
        ${WEBCORE_DIR}/css/typedom/CSSTransformMatrixSerialize.swift
        ${WEBCORE_DIR}/css/typedom/CSSTransformSkewPerspMatrix.swift
        ${WEBCORE_DIR}/css/typedom/CSSTransformValue.swift
        ${WEBCORE_DIR}/css/typedom/CSSTypedOMCoreValues.swift
        ${WEBCORE_DIR}/css/typedom/CSSTypedOMStringHelpers.swift
        ${WEBCORE_DIR}/css/typedom/CSSUnitValue.swift
        ${WEBCORE_DIR}/css/typedom/CSSUnitValuePropertyRange.swift
        ${WEBCORE_DIR}/css/typedom/CSSUnparsedAndVarValue.swift
        ${WEBCORE_DIR}/css/typedom/StylePropertyMapMutable.swift
        ${WEBCORE_DIR}/css/typedom/StylePropertyMapReadOnly.swift
        ${WEBCORE_DIR}/style/ElementRuleCollectorSwift.swift
        ${WEBCORE_DIR}/style/RuleFeatureSwift.swift
        ${WEBCORE_DIR}/style/RuleSetSwift.swift
        ${WEBCORE_DIR}/style/StyleInvalidationSwift.swift
        ${WEBCORE_DIR}/Modules/indexeddb/IDBCursor.swift
        ${WEBCORE_DIR}/Modules/indexeddb/IDBDatabase.swift
        ${WEBCORE_DIR}/Modules/indexeddb/IDBFactory.swift
        ${WEBCORE_DIR}/Modules/indexeddb/IDBIndex.swift
        ${WEBCORE_DIR}/Modules/indexeddb/IDBKey.swift
        ${WEBCORE_DIR}/Modules/indexeddb/IDBKeyPath.swift
        ${WEBCORE_DIR}/Modules/indexeddb/IDBObjectStore.swift
        ${WEBCORE_DIR}/Modules/indexeddb/IDBRequest.swift
        ${WEBCORE_DIR}/Modules/indexeddb/IDBTransaction.swift
        ${WEBCORE_DIR}/Modules/indexeddb/client/IDBConnectionProxy.swift
        ${WEBCORE_DIR}/Modules/indexeddb/client/IDBConnectionProxyRequestState.swift
        ${WEBCORE_DIR}/Modules/indexeddb/client/IDBConnectionProxyTransactionState.swift
        ${WEBCORE_DIR}/Modules/indexeddb/client/IDBConnectionToServer.swift
        ${WEBCORE_DIR}/Modules/indexeddb/server/IDBConnectionToClient.swift
        ${WEBCORE_DIR}/Modules/indexeddb/server/IDBSerialization.swift
        ${WEBCORE_DIR}/Modules/indexeddb/server/IDBServerBackingStore.swift
        ${WEBCORE_DIR}/Modules/indexeddb/server/IDBServerContainers.swift
        ${WEBCORE_DIR}/Modules/indexeddb/server/IDBServerCore.swift
        ${WEBCORE_DIR}/Modules/indexeddb/server/IDBServerRouter.swift
        ${WEBCORE_DIR}/Modules/indexeddb/server/IDBServerShared.swift
        ${WEBCORE_DIR}/Modules/indexeddb/server/MemoryIDBCursor.swift
        ${WEBCORE_DIR}/Modules/indexeddb/server/MemoryIDBDatabaseState.swift
        ${WEBCORE_DIR}/Modules/indexeddb/server/MemoryIDBIndex.swift
        ${WEBCORE_DIR}/Modules/indexeddb/server/MemoryIDBKey.swift
        ${WEBCORE_DIR}/Modules/indexeddb/server/MemoryIDBKeyTable.swift
        ${WEBCORE_DIR}/Modules/indexeddb/server/MemoryIDBObjectStore.swift
        ${WEBCORE_DIR}/Modules/indexeddb/server/MemoryIDBRecords.swift
        ${WEBCORE_DIR}/Modules/indexeddb/server/MemoryIDBTransaction.swift
        ${WEBCORE_DIR}/Modules/indexeddb/server/MemoryIndexValueStore.swift
        ${WEBCORE_DIR}/Modules/indexeddb/server/ServerOpenDBRequest.swift
        ${WEBCORE_DIR}/Modules/indexeddb/server/SQLiteIDBStore.swift
        ${WEBCORE_DIR}/Modules/indexeddb/server/SQLiteIDBStoreCursor.swift
        ${WEBCORE_DIR}/Modules/indexeddb/server/SQLiteIDBStoreTransaction.swift
        ${WEBCORE_DIR}/Modules/indexeddb/server/SwiftIDBServer.swift
        ${WEBCORE_DIR}/Modules/indexeddb/server/SwiftIDBStore.swift
        ${WEBCORE_DIR}/Modules/indexeddb/server/UniqueIDBDatabase+Operations.swift
        ${WEBCORE_DIR}/Modules/indexeddb/server/UniqueIDBDatabase+SizeEstimation.swift
        ${WEBCORE_DIR}/Modules/indexeddb/server/UniqueIDBDatabase.swift
        ${WEBCORE_DIR}/Modules/indexeddb/server/UniqueIDBDatabaseConnection.swift
        ${WEBCORE_DIR}/Modules/indexeddb/server/UniqueIDBDatabaseTransaction.swift
        ${WEBCORE_DIR}/dom/TextEncodingDOM.swift
        ${WEBCORE_DIR}/html/parser/HTMLEntityParser.swift
        ${WEBCORE_DIR}/html/parser/HTMLFastPathParser.swift
        ${WEBCORE_DIR}/html/parser/HTMLPreloadScanner.swift
        ${WEBCORE_DIR}/html/parser/HTMLTokenizer.swift
        ${WEBCORE_DIR}/html/parser/HTMLConstructionSite.swift
        ${WEBCORE_DIR}/html/parser/HTMLElementStack.swift
        ${WEBCORE_DIR}/html/parser/HTMLTreeBuilder.swift
        ${WEBCORE_DIR}/loader/TextResourceDecoder.swift
        ${WEBCORE_DIR}/platform/graphics/transforms/TransformationMatrix.swift
        ${WEBCORE_DIR}/platform/sql/SQLiteFileSystem.swift
        ${WEBCORE_DIR}/platform/sql/SwiftSQLiteDatabase.swift
        ${WEBCORE_DIR}/platform/sql/SwiftSQLiteStatement.swift
        ${WEBCORE_DIR}/platform/sql/SwiftSQLiteTransaction.swift
        ${WEBCORE_DIR}/style/values/transforms/StyleTransformFunctionSwift.swift
        ${WEBCORE_DIR}/style/values/transforms/StyleTransformListSwift.swift
        ${WEBCORE_DIR}/workers/service/server/SWRegistrationDatabase.swift
        ${WEBCORE_DIR}/platform/KeyboardScrollingAnimator.swift
        ${WEBCORE_DIR}/platform/LayoutUnit+Comparable.swift
        ${WEBCORE_DIR}/platform/ScrollAnimator.swift
        ${WEBCORE_DIR}/platform/ScrollAnimatorScrollPhysicsClient.swift
        ${WEBCORE_DIR}/platform/ScrollPhysicsAnimations.swift
        ${WEBCORE_DIR}/platform/ScrollPhysicsClientProtocol.swift
        ${WEBCORE_DIR}/platform/ScrollPhysicsController.swift
        ${WEBCORE_DIR}/platform/ScrollPhysicsGeometry.swift
        ${WEBCORE_DIR}/platform/ScrollSnapAnimationState.swift
        ${WEBCORE_DIR}/platform/ScrollView.swift
        ${WEBCORE_DIR}/platform/Scrollbar.swift
        ${WEBCORE_DIR}/platform/ScrollbarThemeComposite.swift
        ${WEBCORE_DIR}/platform/ScrollableArea.swift
        ${WEBCORE_DIR}/platform/StyleAppearance.swift
        ${WEBCORE_DIR}/platform/Theme.swift
        ${WEBCORE_DIR}/platform/ThemeTypes.swift
        ${WEBCORE_DIR}/platform/graphics/controls/ControlPart.swift
        ${WEBCORE_DIR}/platform/graphics/controls/ControlStyle.swift
        ${WEBCORE_DIR}/platform/graphics/controls/SliderTrackPart.swift
        ${WEBCORE_DIR}/rendering/RenderAttachment.swift
        ${WEBCORE_DIR}/rendering/RenderButton.swift
        ${WEBCORE_DIR}/rendering/RenderFileUploadControl.swift
        ${WEBCORE_DIR}/rendering/RenderListBox.swift
        ${WEBCORE_DIR}/rendering/RenderMenuList.swift
        ${WEBCORE_DIR}/rendering/RenderMeter.swift
        ${WEBCORE_DIR}/rendering/RenderSlider.swift
        ${WEBCORE_DIR}/rendering/RenderTextControlSingleLine.swift
        ${WEBCORE_DIR}/rendering/RenderTheme+Adjust.swift
        ${WEBCORE_DIR}/rendering/RenderTheme+Paint.swift
        ${WEBCORE_DIR}/rendering/RenderTheme+States.swift
        ${WEBCORE_DIR}/rendering/RenderTheme.swift
        # Outside ENABLE_ASYNC_SCROLLING, as ScrollingCoordinator.cpp is.
        ${WEBCORE_DIR}/page/scrolling/ScrollingCoordinator.swift
        ${WEBCORE_DIR}/page/scrolling/ScrollAnchoringController.swift
        ${WebCore_DERIVED_SOURCES_DIR}/CSSPropertyParsingSwift.swift
    )
    if (ENABLE_ASYNC_SCROLLING)
        # The scrolling tree, which only its C++ (ENABLE(ASYNC_SCROLLING)) calls.
        target_sources(WebCore PRIVATE
            ${WEBCORE_DIR}/page/scrolling/AsyncScrollingCoordinator.swift
            ${WEBCORE_DIR}/page/scrolling/ScrollingStateFixedNode.swift
            ${WEBCORE_DIR}/page/scrolling/ScrollingStateFrameHostingNode.swift
            ${WEBCORE_DIR}/page/scrolling/ScrollingStateFrameScrollingNode.swift
            ${WEBCORE_DIR}/page/scrolling/ScrollingStateNode.swift
            ${WEBCORE_DIR}/page/scrolling/ScrollingStateOverflowScrollProxyNode.swift
            ${WEBCORE_DIR}/page/scrolling/ScrollingStateOverflowScrollingNode.swift
            ${WEBCORE_DIR}/page/scrolling/ScrollingStatePluginHostingNode.swift
            ${WEBCORE_DIR}/page/scrolling/ScrollingStatePluginScrollingNode.swift
            ${WEBCORE_DIR}/page/scrolling/ScrollingStatePositionedNode.swift
            ${WEBCORE_DIR}/page/scrolling/ScrollingStateScrollingNode.swift
            ${WEBCORE_DIR}/page/scrolling/ScrollingStateStickyNode.swift
            ${WEBCORE_DIR}/page/scrolling/ScrollingStateTree.swift
            ${WEBCORE_DIR}/page/scrolling/ScrollingTree.swift
            ${WEBCORE_DIR}/page/scrolling/ScrollingTreeFixedNode.swift
            ${WEBCORE_DIR}/page/scrolling/ScrollingTreeFrameHostingNode.swift
            ${WEBCORE_DIR}/page/scrolling/ScrollingTreeFrameScrollingNode.swift
            ${WEBCORE_DIR}/page/scrolling/ScrollingTreeLatchingController.swift
            ${WEBCORE_DIR}/page/scrolling/ScrollLatchingController.swift
            ${WEBCORE_DIR}/page/scrolling/ScrollingTreeNode.swift
            ${WEBCORE_DIR}/page/scrolling/ScrollingTreeOverflowScrollProxyNode.swift
            ${WEBCORE_DIR}/page/scrolling/ScrollingTreePluginHostingNode.swift
            ${WEBCORE_DIR}/page/scrolling/ScrollingTreePositionedNode.swift
            ${WEBCORE_DIR}/page/scrolling/ScrollingTreeScrollingNode.swift
            ${WEBCORE_DIR}/page/scrolling/ScrollingTreeStickyNode.swift
            ${WEBCORE_DIR}/page/scrolling/ThreadedScrollingCoordinator.swift
            ${WEBCORE_DIR}/page/scrolling/ThreadedScrollingTree.swift
            ${WEBCORE_DIR}/page/scrolling/ThreadedScrollingTreeScrollingNodeDelegate.swift
        )
    endif ()
    # USE(COORDINATED_GRAPHICS), which the compositing Swift (RenderLayerCompositor, RenderLayerBacking) tests.
    if (USE_COORDINATED_GRAPHICS)
        webkit_target_add_swift_options(WebCore "-D USE_COORDINATED_GRAPHICS")
    endif ()

    # C++ sources that include WebCoreSwift-Generated.h.
    set(WebCore_SWIFT_INTEROP_SOURCES SwiftStubInterop.cpp)
    # The WebCore_Private submodules (below) WebCore's Swift imports besides PlatformExportMacros, and the
    # headers it imports one by one from Core (a relative path is under Source/WebCore).
    set(_webcore_swift_modules "")
    set(_webcore_swift_core_submodules)

    # The scrolling thread's scroll delegate (ThreadedScrollingTreeScrollingNodeDelegate), which is Swift: the
    # coordinated graphics ports' scrolling thread (PlatformEnableGlib.h) and PlayStation's ENABLE_SCROLLING_THREAD.
    if (ENABLE_SCROLLING_THREAD OR (ENABLE_ASYNC_SCROLLING AND USE_COORDINATED_GRAPHICS))
        target_sources(WebCore PRIVATE
            ${WEBCORE_DIR}/page/scrolling/mac/ScrollingTreeScrollingNodeDelegateMac.swift
        )
        webkit_target_add_swift_options(WebCore "-D ENABLE_SCROLLING_THREAD")
        if (USE_COORDINATED_GRAPHICS)
            list(REMOVE_ITEM WebCore_SOURCES page/scrolling/coordinated/ScrollingTreeScrollingNodeDelegateCoordinated.cpp)
            list(APPEND WebCore_SWIFT_INTEROP_SOURCES
                page/scrolling/coordinated/ScrollingTreeScrollingNodeDelegateCoordinated.cpp)
        endif ()
        string(APPEND _webcore_swift_modules
            "    explicit module ScrollingTreeScrollPhysicsClient {\n"
            "        header \"${WEBCORE_DIR}/page/scrolling/ScrollingTreeScrollPhysicsClient.h\"\n"
            "        requires cplusplus\n"
            "        export *\n"
            "    }\n")
    endif ()

    # The media constraints' fitness distance and settings selection (MediaConstraintsEngine.swift), which
    # MediaConstraintsEvaluation.cpp calls, the capture sources' size and frame rate decisions
    # (CaptureSourceDecisions.swift, the @implementation of CaptureSourceDecisions.h), which RealtimeMediaSource.cpp
    # and the mock sources call, and the mock camera's settings and capabilities (MockVideoSettings.swift, the
    # @implementation of MockVideoSettings.h), which MockRealtimeVideoSource.cpp calls: there is no C++ for them.
    if (ENABLE_MEDIA_STREAM)
        target_sources(WebCore PRIVATE
            ${WEBCORE_DIR}/platform/mediastream/CaptureSourceDecisions.swift
            ${WEBCORE_DIR}/platform/mediastream/MediaConstraintsEngine.swift
            ${WEBCORE_DIR}/platform/mock/MockVideoSettings.swift
        )
        webkit_target_add_swift_options(WebCore "-D ENABLE_MEDIA_STREAM")
        list(APPEND WebCore_SWIFT_INTEROP_SOURCES platform/mediastream/MediaConstraintsEvaluation.cpp)
        list(APPEND _webcore_swift_core_submodules
            platform/mediastream/CaptureSourceDecisions.h
            platform/mediastream/MediaConstraintsSwiftBridge.h
            platform/mock/MockVideoSettings.h)
    endif ()

    if (ENABLE_WEBGL)
        # WebGL's Swift module, WebCoreWebGL, as on the Apple ports. WebCore is an object library here, so the libraries
        # that link its objects link the module's archive whole: the linker would drop the members that hold only
        # types and conformances.
        add_subdirectory(platform/graphics/angle/swift)
        target_link_libraries(WebCore PRIVATE "$<LINK_LIBRARY:WHOLE_ARCHIVE,WebCoreWebGL>")
        target_sources(WebCore PRIVATE ${_webcore_webgl_swift_sources})
        # The images that link WebCore's objects link the archive whole, above: an ELF object's auto-link of it
        # (WEBKIT_LINK_SWIFT_RUNTIME) would put it on the link line a second time, ahead of the whole one.
        webkit_target_add_swift_options(WebCore
            "-I${WebCoreWebGL_SWIFT_MODULE_DIR}"
            "-Xcc -I${WebCoreWebGL_INTEROP_MODULE_DIR}"
            "-Xfrontend -disable-autolink-library -Xfrontend WebCoreWebGL")
        # The C++ that calls WebCoreWebGL's Swift, through the headers beside its module maps.
        list(REMOVE_ITEM WebCore_SOURCES platform/graphics/angle/GraphicsContextGLANGLE.cpp platform/graphics/egl/GraphicsContextGLEGL.cpp)
        list(APPEND WebCore_SWIFT_INTEROP_SOURCES
            platform/graphics/angle/GLLentMemory.cpp
            platform/graphics/angle/GraphicsContextGLANGLE.cpp

            platform/graphics/egl/GraphicsContextGLEGL.cpp
        )
        list(APPEND _webcore_swift_core_submodules platform/graphics/angle/GraphicsContextGLANGLE.h)
        # Their headers, which each Swift file imports as WebCore_Private.Core.<Name>. The Apple ports need no list: their
        # WebCore_Private.modulemap's umbrella is PrivateHeaders.
        list(APPEND _webcore_swift_core_submodules
            html/canvas/ANGLEInstancedArrays.h
            html/canvas/EXTBlendMinMax.h
            html/canvas/EXTClipControl.h
            html/canvas/EXTColorBufferFloat.h
            html/canvas/EXTColorBufferHalfFloat.h
            html/canvas/EXTConservativeDepth.h
            html/canvas/EXTDepthClamp.h
            html/canvas/EXTDisjointTimerQuery.h
            html/canvas/EXTDisjointTimerQueryWebGL2.h
            html/canvas/EXTFloatBlend.h
            html/canvas/EXTFragDepth.h
            html/canvas/EXTPolygonOffsetClamp.h
            html/canvas/EXTRenderSnorm.h
            html/canvas/EXTShaderTextureLOD.h
            html/canvas/EXTTextureCompressionBPTC.h
            html/canvas/EXTTextureCompressionRGTC.h
            html/canvas/EXTTextureFilterAnisotropic.h
            html/canvas/EXTTextureMirrorClampToEdge.h
            html/canvas/EXTTextureNorm16.h
            html/canvas/EXTsRGB.h
            html/canvas/KHRParallelShaderCompile.h
            html/canvas/NVShaderNoperspectiveInterpolation.h
            html/canvas/OESDrawBuffersIndexed.h
            html/canvas/OESElementIndexUint.h
            html/canvas/OESFBORenderMipmap.h
            html/canvas/OESSampleVariables.h
            html/canvas/OESShaderMultisampleInterpolation.h
            html/canvas/OESStandardDerivatives.h
            html/canvas/OESTextureFloat.h
            html/canvas/OESTextureFloatLinear.h
            html/canvas/OESTextureHalfFloat.h
            html/canvas/OESTextureHalfFloatLinear.h
            html/canvas/OESVertexArrayObject.h
            html/canvas/WebGL2RenderingContext.h
            html/canvas/WebGLBlendFuncExtended.h
            html/canvas/WebGLBuffer.h
            html/canvas/WebGLClipCullDistance.h
            html/canvas/WebGLColorBufferFloat.h
            html/canvas/WebGLCompressedTextureASTC.h
            html/canvas/WebGLCompressedTextureETC.h
            html/canvas/WebGLCompressedTextureETC1.h
            html/canvas/WebGLCompressedTexturePVRTC.h
            html/canvas/WebGLCompressedTextureS3TC.h
            html/canvas/WebGLCompressedTextureS3TCsRGB.h
            html/canvas/WebGLCopyElementImageConfig.h
            html/canvas/WebGLDebugShaders.h
            html/canvas/WebGLDefaultFramebuffer.h
            html/canvas/WebGLDepthTexture.h
            html/canvas/WebGLDrawBuffers.h
            html/canvas/WebGLDrawInstancedBaseVertexBaseInstance.h
            html/canvas/WebGLFramebuffer.h
            html/canvas/WebGLLoseContext.h
            html/canvas/WebGLMultiDraw.h
            html/canvas/WebGLMultiDrawInstancedBaseVertexBaseInstance.h
            html/canvas/WebGLObject.h
            html/canvas/WebGLPolygonMode.h
            html/canvas/WebGLProgram.h
            html/canvas/WebGLProvokingVertex.h
            html/canvas/WebGLQuery.h
            html/canvas/WebGLRenderSharedExponent.h
            html/canvas/WebGLRenderbuffer.h
            html/canvas/WebGLRenderingContext.h
            html/canvas/WebGLRenderingContextBase.h
            html/canvas/WebGLSampler.h
            html/canvas/WebGLShader.h
            html/canvas/WebGLShaderPrecisionFormat.h
            html/canvas/WebGLStencilTexturing.h
            html/canvas/WebGLSync.h
            html/canvas/WebGLTexture.h
            html/canvas/WebGLTimerQueryEXT.h
            html/canvas/WebGLTransformFeedback.h
            html/canvas/WebGLUniformLocation.h
            html/canvas/WebGLUtilities.h
            html/canvas/WebGLVertexArrayObject.h
            html/canvas/WebGLVertexArrayObjectBase.h
            html/canvas/WebGLVertexArrayObjectOES.h

            platform/graphics/GraphicsContextGL.h
            platform/graphics/GraphicsContextGLImageExtractor.h
        )
    endif ()

    list(APPEND WebCore_SWIFT_INTEROP_SOURCES html/parser/HTMLDocumentParserFastPath.cpp)
    string(APPEND _webcore_swift_modules
        "    explicit module HTMLFastPathParserTypes {\n"
        "        header \"${WEBCORE_DIR}/html/parser/HTMLFastPathParserTypes.h\"\n"
        "        requires cplusplus\n"
        "        export *\n"
        "    }\n")
    list(APPEND _webcore_swift_core_submodules
        dom/Attribute.h dom/ContainerNode.h dom/Document.h dom/Element.h html/HTMLElement.h
        ${WebCore_DERIVED_SOURCES_DIR}/HTMLElementFactory.h html/parser/HTMLNameCache.h dom/Node.h
        ${WebCore_DERIVED_SOURCES_DIR}/NodeName.h dom/QualifiedName.h dom/Text.h)
    # Document's map of std::unique_ptr<Locale>: with the MSVC and GNU standard libraries the importer instantiates its
    # destructor, which needs Locale's definition, so the Document submodule has PlatformLocale.h too.
    set(_webcore_swift_core_submodule_headers_Document platform/text/PlatformLocale.h)
    if (USE_COORDINATED_GRAPHICS)
        # ScrollingStateNode.h includes CoordinatedPlatformLayer.h (PlatformLayer), whose buffers are
        # std::optional<std::unique_ptr<CoordinatedPlatformLayerBuffer>>: the importer instantiates their destructors
        # too.
        set(_webcore_swift_core_submodule_headers_ScrollingStateNode
            platform/graphics/coordinated/CoordinatedPlatformLayerBuffer.h)
    endif ()
    # The importer emits a call of Node's virtual serializeNode(), which returns a SerializedNode by value.
    set(_webcore_swift_core_submodule_headers_Node dom/SerializedNode.h)

    list(APPEND WebCore_SWIFT_INTEROP_SOURCES
        html/parser/HTMLTokenizer.cpp
        html/track/WebVTTTokenizer.cpp
        xml/parser/XMLDocumentParserLibxml2.cpp)
    list(APPEND _webcore_swift_core_submodules
        platform/text/SegmentedString.h html/parser/HTMLToken.h html/parser/HTMLTokenizer.h
        html/parser/HTMLEntityParser.h html/parser/HTMLEntityTable.h css/parser/CSSTokenizerInputStream.h)

    list(APPEND WebCore_SWIFT_INTEROP_SOURCES css/parser/CSSTokenizer.cpp)
    list(APPEND _webcore_swift_core_submodules css/parser/CSSParserToken.h css/parser/CSSTokenizerSwiftTypes.h)

    list(APPEND WebCore_SWIFT_INTEROP_SOURCES css/parser/CSSParserFastPaths.cpp)
    list(APPEND _webcore_swift_core_submodules css/parser/CSSParserFastPathsSwiftTypes.h)

    list(APPEND WebCore_SWIFT_INTEROP_SOURCES ${_webcore_css_calc_swift_interop_sources})
    list(APPEND WebCore_SWIFT_INTEROP_SOURCES ${_webcore_css_selector_swift_interop_sources})
    list(APPEND _webcore_swift_core_submodules css/calc/CSSCalcSwiftTypes.h css/parser/CSSParserToken.h
        style/AnchorPositionEvaluator.h)

    list(APPEND WebCore_SWIFT_INTEROP_SOURCES ${_webcore_css_values_swift_interop_sources})
    list(APPEND _webcore_swift_core_submodules css/CSSValuesSwiftTypes.h css/CSSUnits.h css/CSSValue.h)

    list(APPEND _webcore_swift_core_submodules css/parser/CSSPropertyConsumerSwiftTypes.h)
    list(APPEND _webcore_swift_core_submodules css/parser/CSSParserIdioms.h)
    list(APPEND _webcore_swift_core_submodules css/parser/CSSPropertyConsumerSwiftBuilders.h)
    # A registered custom property's syntax, which the consumers' Swift reads (a private header in Xcode).
    list(APPEND _webcore_swift_core_submodules css/parser/CSSCustomPropertySyntax.h)
    # The position values and the CSS::Position they hold, which the consumers' Swift builds.
    list(APPEND _webcore_swift_core_submodules css/CSSPositionValue.h css/values/primitives/CSSPosition.h)
    list(APPEND _webcore_swift_core_submodules
        css/CSSKeywordValueInlines.h
        css/CSSPrimitiveValue.h
        css/CSSProperty.h
        css/CSSValue.h
    )
    list(APPEND _webcore_swift_core_submodules
        css/CSSFunctionValue.h
        css/CSSTransformListValue.h
        css/CSSUnits.h

        css/typedom/CSSNumericValue.h
        css/typedom/CSSOMKeywordValue.h
        css/typedom/CSSOMVariableReferenceValue.h
        css/typedom/CSSStyleValue.h
        css/typedom/CSSTypedOMSwiftBridge.h
        css/typedom/CSSUnitValue.h
        css/typedom/CSSUnparsedValue.h
        css/typedom/MainThreadStylePropertyMapReadOnly.h
        css/typedom/StylePropertyMap.h
        css/typedom/StylePropertyMapReadOnly.h

        css/typedom/color/CSSOMColorValue.h

        css/typedom/numeric/CSSMathValue.h
        css/typedom/numeric/CSSNumericArray.h
        css/typedom/numeric/CSSNumericBaseType.h

        css/typedom/transform/CSSMatrixComponent.h
        css/typedom/transform/CSSPerspective.h
        css/typedom/transform/CSSRotate.h
        css/typedom/transform/CSSScale.h
        css/typedom/transform/CSSSkew.h
        css/typedom/transform/CSSSkewX.h
        css/typedom/transform/CSSSkewY.h
        css/typedom/transform/CSSTransformComponent.h
        css/typedom/transform/CSSTransformValue.h
        css/typedom/transform/CSSTranslate.h
    )
    # The transform sources call style/values/transforms/*Swift.swift's entry points through WebCore-Swift.h.
    list(APPEND _webcore_swift_core_submodules style/values/transforms/StyleTransformFunction.h
        style/values/transforms/StyleTransformList.h style/values/transforms/StyleTransformSwiftTypes.h
        style/values/primitives/StylePrimitiveNumericTypes+Blending.h)
    # The HTML tree builder's and TransformationMatrix's Swift.
    list(APPEND _webcore_swift_core_submodules
        dom/Comment.h
        dom/CustomElementRegistry.h
        dom/DocumentFragment.h
        dom/DocumentType.h
        dom/ElementInlines.h
        dom/ExceptionOr.h
        html/HTMLDocument.h
        html/parser/HTMLDocumentParser.h
        html/HTMLFormElement.h
        html/HTMLHtmlElement.h
        html/HTMLMaybeFormAssociatedCustomElement.h
        html/parser/HTMLParserOptions.h
        html/HTMLScriptElement.h
        html/HTMLTemplateElement.h
        html/parser/HTMLTreeBuilderSwiftSupport.h
        html/HTMLUnknownElement.h
        bindings/js/JSCustomElementInterface.h
        dom/ProcessingInstruction.h
        ${WebCore_DERIVED_SOURCES_DIR}/Settings.h
        dom/ShadowRoot.h
        platform/graphics/transforms/TransformationMatrix.h)
    # The scrolling Swift's: the headers it imports one by one, and ScrollPhysicsTypes and
    # ScrollAnimatorScrollPhysicsClient, which it imports as submodules of their own, as in WebCore_Private.modulemap.
    list(APPEND _webcore_swift_core_submodules
        platform/BoxExtents.h
        platform/BoxSides.h
        platform/graphics/CornerRadii.h
        platform/graphics/DoublePoint.h
        platform/graphics/FloatPoint.h
        platform/graphics/FloatRect.h
        platform/graphics/FloatSize.h
        page/FrameIdentifier.h
        platform/graphics/IntPoint.h
        platform/graphics/IntRect.h
        platform/graphics/IntSize.h
        platform/KeyboardScroll.h
        platform/graphics/LayoutPoint.h
        platform/graphics/LayoutRect.h
        platform/graphics/LayoutSize.h
        platform/PlatformEvent.h
        platform/PlatformWheelEvent.h
        platform/ProcessQualified.h
        platform/RectEdges.h
        platform/RubberbandingState.h
        platform/ScrollAlignment.h
        platform/ScrollExtents.h
        page/scrolling/ScrollSnapOffsetsInfo.h
        platform/ScrollTypes.h
        platform/ScrollView.h
        page/scrolling/ScrollingCoordinatorTypes.h
        platform/ScrollingEffectsClock.h
        page/scrolling/ScrollingNodeID.h
        page/scrolling/ScrollingStateNode.h
        page/scrolling/ScrollingTree.h
        page/scrolling/ScrollingTreeFrameHostingNode.h
        page/scrolling/ScrollingTreeFrameScrollingNode.h
        page/scrolling/ScrollingTreeNode.h
        page/scrolling/ScrollingTreeOverflowScrollProxyNode.h
        page/scrolling/ScrollingTreeScrollingNode.h
        platform/animation/TimingFunction.h)
    # The IndexedDB backing stores' Swift.
    list(APPEND _webcore_swift_core_submodules
        Modules/indexeddb/IDBGetAllResult.h
        Modules/indexeddb/IDBGetResult.h
        Modules/indexeddb/IDBKeyData.h
        Modules/indexeddb/IDBKeyRangeData.h
        Modules/indexeddb/IDBTransactionDurability.h
        Modules/indexeddb/IDBTransactionMode.h
        Modules/indexeddb/IDBValue.h
        Modules/indexeddb/IndexedDB.h
        Modules/indexeddb/server/SQLiteIDBStoreTypes.h
        Modules/indexeddb/server/SwiftIDBTypes.h
        Modules/indexeddb/shared/IDBCursorInfo.h
        Modules/indexeddb/shared/IDBDatabaseInfo.h
        Modules/indexeddb/shared/IDBError.h
        Modules/indexeddb/shared/IDBIndexInfo.h
        Modules/indexeddb/shared/IDBObjectStoreInfo.h
        Modules/indexeddb/shared/IDBResourceIdentifier.h
        Modules/indexeddb/shared/IDBTransactionInfo.h
        Modules/indexeddb/shared/IndexKey.h
        platform/ThreadSafeDataBuffer.h
        platform/sql/SQLiteDatabase.h
        platform/sql/SQLiteStatement.h
        platform/sql/SQLiteTransaction.h)
    # The SQLite API's Swift and the service worker registration database's.
    list(APPEND _webcore_swift_core_submodules
        platform/sql/SQLiteConnection.h
        platform/sql/SQLiteFileSystem.h
        workers/service/server/SWRegistrationDatabase.h
        workers/service/server/SWRegistrationDatabaseRecords.h)
    # The headers the scrollbar, scrolling coordinator and scroll anchoring Swift imports one by one.
    list(APPEND _webcore_swift_core_submodules
        dom/DocumentClasses.h
        editing/Editing.h
        page/DeprecatedGlobalSettings.h
        page/LocalFrame.h
        page/LocalFrameView.h
        page/Page.h
        page/scrolling/ScrollAnchoringController.h
        page/scrolling/ScrollingCoordinator.h
        platform/Logging.h
        platform/Scrollbar.h
        platform/ScrollbarTheme.h
        platform/ScrollbarThemeComposite.h
        platform/graphics/GraphicsLayer.h
        platform/graphics/GraphicsLayerAnimation.h
        rendering/RenderBlock.h
        rendering/RenderBox.h
        rendering/RenderElement.h
        rendering/RenderLayer.h
        rendering/RenderLayerModelObject.h
        rendering/RenderLayerScrollableArea.h
        rendering/RenderObject.h
        rendering/RenderObjectStyle.h)
    if (ENABLE_ASYNC_SCROLLING)
        # The headers the scrolling state and scrolling tree Swift imports one by one.
        list(APPEND _webcore_swift_core_submodules
            page/Frame.h
            page/scrolling/AsyncScrollingCoordinator.h
            page/scrolling/ScrollingConstraints.h
            page/scrolling/ScrollingStateFixedNode.h
            page/scrolling/ScrollingStateFrameHostingNode.h
            page/scrolling/ScrollingStateFrameScrollingNode.h
            page/scrolling/ScrollingStateOverflowScrollProxyNode.h
            page/scrolling/ScrollingStateOverflowScrollingNode.h
            page/scrolling/ScrollingStatePluginHostingNode.h
            page/scrolling/ScrollingStatePluginScrollingNode.h
            page/scrolling/ScrollingStatePositionedNode.h
            page/scrolling/ScrollingStateScrollingNode.h
            page/scrolling/ScrollingStateStickyNode.h
            page/scrolling/ScrollingStateTree.h
            page/scrolling/ScrollingTreeFixedNode.h
            page/scrolling/ScrollingTreeOverflowScrollingNode.h
            page/scrolling/ScrollingTreePluginHostingNode.h
            page/scrolling/ScrollingTreePositionedNode.h
            page/scrolling/ScrollingTreeStickyNode.h
            page/scrolling/ScrollingTreeViewportConstrainedNode.h
            page/scrolling/ThreadedScrollingCoordinator.h
            page/scrolling/ThreadedScrollingTree.h
            page/scrolling/ThreadedScrollingTreeScrollingNodeDelegate.h
            platform/LayoutUnit.h
            rendering/RenderLayerCompositor.h)
    endif ()
    string(APPEND _webcore_swift_modules
        "    explicit module ScrollPhysicsTypes {\n"
        "        header \"${WEBCORE_DIR}/platform/ScrollPhysicsTypes.h\"\n"
        "        requires cplusplus\n"
        "        export *\n"
        "    }\n"
        "    explicit module ScrollAnimatorScrollPhysicsClient {\n"
        "        header \"${WEBCORE_DIR}/platform/ScrollAnimatorScrollPhysicsClient.h\"\n"
        "        requires cplusplus\n"
        "        export *\n"
        "    }\n")
    # WebCore's Swift that every port's C++ calls, with ENABLE_WEBCORE_SWIFT as on the Apple ports (the C++ that calls it
    # has no other implementation): the sources, the headers they import one by one, and their C++.
    webkit_target_compile_definitions(WebCore PRIVATE ENABLE_WEBCORE_SWIFT=1)
    if (WIN32)
        # WebCore's Swift module compiles in one command with hundreds of sources and -I flags, longer than a Windows
        # command line can be (32767 characters): put its flags in a response file, which swiftc-wrapper.py reads.
        set(CMAKE_NINJA_FORCE_RESPONSE_FILE ON)
    endif ()
    target_sources(WebCore PRIVATE
        ${WEBCORE_DIR}/html/parser/HTMLMetaCharsetParser.swift
        ${WEBCORE_DIR}/html/parser/HTMLMicrosyntaxCodeUnit.swift
        ${WEBCORE_DIR}/html/parser/HTMLParserIdioms.swift
        ${WEBCORE_DIR}/html/parser/HTMLSrcsetParser.swift
        ${WEBCORE_DIR}/loader/HTTPHeaderField.swift
        ${WEBCORE_DIR}/loader/LinkHeader.swift
        ${WEBCORE_DIR}/loader/ServerTimingParser.swift
        ${WEBCORE_DIR}/page/csp/ContentSecurityPolicyDirective.swift
        ${WEBCORE_DIR}/page/csp/ContentSecurityPolicyDirectiveList.swift
        ${WEBCORE_DIR}/page/csp/ContentSecurityPolicyDirectiveListVector.swift
        ${WEBCORE_DIR}/page/csp/ContentSecurityPolicyDirectiveNames.swift
        ${WEBCORE_DIR}/page/csp/ContentSecurityPolicyMediaListDirective.swift
        ${WEBCORE_DIR}/page/csp/ContentSecurityPolicySource.swift
        ${WEBCORE_DIR}/page/csp/ContentSecurityPolicySourceList.swift
        ${WEBCORE_DIR}/page/csp/ContentSecurityPolicySourceStore.swift
        ${WEBCORE_DIR}/page/csp/ContentSecurityPolicyTrustedTypesDirective.swift
        ${WEBCORE_DIR}/platform/DateComponents.swift
        ${WEBCORE_DIR}/platform/graphics/Arm64Truncating.swift
        ${WEBCORE_DIR}/platform/graphics/AV1Utilities.swift
        ${WEBCORE_DIR}/platform/graphics/CheckedMath.swift
        ${WEBCORE_DIR}/platform/graphics/filters/FilterApply.swift
        ${WEBCORE_DIR}/platform/graphics/filters/FilterDescriptions.swift
        ${WEBCORE_DIR}/platform/graphics/filters/FilterEngine.swift
        ${WEBCORE_DIR}/platform/graphics/filters/FilterGeometryMath.swift
        ${WEBCORE_DIR}/platform/graphics/filters/FilterImageImpl.swift
        ${WEBCORE_DIR}/platform/graphics/filters/FilterMath.swift
        ${WEBCORE_DIR}/platform/graphics/filters/LightingModel.swift
        ${WEBCORE_DIR}/platform/graphics/filters/ParallelRows.swift
        ${WEBCORE_DIR}/platform/graphics/filters/software/FEBlendSoftwareApplier.swift
        ${WEBCORE_DIR}/platform/graphics/filters/software/FEColorMatrixSoftwareApplier.swift
        ${WEBCORE_DIR}/platform/graphics/filters/software/FEComponentTransferSoftwareApplier.swift
        ${WEBCORE_DIR}/platform/graphics/filters/software/FECompositeSoftwareApplier.swift
        ${WEBCORE_DIR}/platform/graphics/filters/software/FECompositeSoftwareArithmeticApplier.swift
        ${WEBCORE_DIR}/platform/graphics/filters/software/FEConvolveMatrixSoftwareApplier.swift
        ${WEBCORE_DIR}/platform/graphics/filters/software/FEDisplacementMapSoftwareApplier.swift
        ${WEBCORE_DIR}/platform/graphics/filters/software/FEDropShadowSoftwareApplier.swift
        ${WEBCORE_DIR}/platform/graphics/filters/software/FEFloodSoftwareApplier.swift
        ${WEBCORE_DIR}/platform/graphics/filters/software/FEGaussianBlurSoftwareApplier.swift
        ${WEBCORE_DIR}/platform/graphics/filters/software/FEImageSoftwareApplier.swift
        ${WEBCORE_DIR}/platform/graphics/filters/software/FELightingSoftwareApplier.swift
        ${WEBCORE_DIR}/platform/graphics/filters/software/FELightingSoftwareParallelApplier.swift
        ${WEBCORE_DIR}/platform/graphics/filters/software/FEMergeSoftwareApplier.swift
        ${WEBCORE_DIR}/platform/graphics/filters/software/FEMorphologySoftwareApplier.swift
        ${WEBCORE_DIR}/platform/graphics/filters/software/FEOffsetSoftwareApplier.swift
        ${WEBCORE_DIR}/platform/graphics/filters/software/FETileSoftwareApplier.swift
        ${WEBCORE_DIR}/platform/graphics/filters/software/FETurbulenceSoftwareApplier.swift
        ${WEBCORE_DIR}/platform/graphics/filters/software/SourceAlphaSoftwareApplier.swift
        ${WEBCORE_DIR}/platform/graphics/filters/software/SourceGraphicSoftwareApplier.swift
        ${WEBCORE_DIR}/platform/graphics/H264Utilities.swift
        ${WEBCORE_DIR}/platform/graphics/HEVCBitstreamParser.swift
        ${WEBCORE_DIR}/platform/graphics/HEVCCodecStrings.swift
        ${WEBCORE_DIR}/platform/graphics/iso/ISOBoxes.swift
        ${WEBCORE_DIR}/platform/graphics/iso/ISOVTTCue.swift
        ${WEBCORE_DIR}/platform/graphics/PixelBufferConversion.swift
        ${WEBCORE_DIR}/platform/graphics/PixelConversion.swift
        ${WEBCORE_DIR}/platform/graphics/PixelConversionScalar.swift
        ${WEBCORE_DIR}/platform/graphics/PixelConversionSIMD.swift
        ${WEBCORE_DIR}/platform/graphics/PixelTransfer.swift
        ${WEBCORE_DIR}/platform/graphics/ShadowBlurDrawing.swift
        ${WEBCORE_DIR}/platform/graphics/ShadowBlurGeometry.swift
        ${WEBCORE_DIR}/platform/graphics/ShadowBlurKernel.swift
        ${WEBCORE_DIR}/platform/graphics/ShareableBitmapLayout.swift
        ${WEBCORE_DIR}/platform/graphics/VP9Utilities.swift
        ${WEBCORE_DIR}/platform/media-parsers/AnnexB.swift
        ${WEBCORE_DIR}/platform/media-parsers/BitReader.swift
        ${WEBCORE_DIR}/platform/media-parsers/ByteCursor.swift
        ${WEBCORE_DIR}/platform/media-parsers/MutableSpanCopy.swift
        ${WEBCORE_DIR}/platform/media-parsers/WTFCompatParsing.swift
        ${WEBCORE_DIR}/platform/network/CacheValidation.swift
        ${WEBCORE_DIR}/platform/network/FormDataBuilder.swift
        ${WEBCORE_DIR}/platform/network/HTTPParsers.swift
        ${WEBCORE_DIR}/platform/network/ParsedContentRange.swift
        ${WEBCORE_DIR}/platform/network/ParsedContentType.swift
        ${WEBCORE_DIR}/platform/network/RFC8941.swift
        ${WEBCORE_DIR}/platform/ReferrerPolicy.swift
        ${WEBCORE_DIR}/rendering/CSSFilterRenderer.swift
        ${WEBCORE_DIR}/svg/graphics/filters/SVGFilterRenderer.swift
    )
    list(APPEND _webcore_swift_core_submodules
        ${WebCore_DERIVED_SOURCES_DIR}/HTTPHeaderNames.h
        animation/CompositeOperation.h
        html/parser/HTMLMicrosyntaxesSwiftTypes.h
        html/parser/HTMLParserIdioms.h
        html/parser/HTMLSrcsetParser.h
        loader/ServerTiming.h
        platform/DateComponents.h
        platform/MediaParsersCxxBridging.h
        platform/ReferrerPolicy.h
        platform/graphics/AV1CodecConfigurationRecord.h
        platform/graphics/AlphaPremultiplication.h
        platform/graphics/AnnexBUtilities.h
        platform/graphics/Color.h
        platform/graphics/ColorSpace.h
        platform/graphics/FloatPoint3D.h
        platform/graphics/FloatQuad.h
        platform/graphics/FloatRoundedRect.h
        platform/graphics/GraphicsContextSwiftBridge.h
        platform/graphics/GraphicsTypes.h
        platform/graphics/ImageBuffer.h
        platform/graphics/ImageBufferAllocator.h
        platform/graphics/NativeImage.h
        platform/graphics/Path.h
        platform/graphics/PathSegmentData.h
        platform/graphics/PixelBuffer.h
        platform/graphics/PixelBufferConversion.h
        platform/graphics/PixelBufferFormat.h
        platform/graphics/PixelBufferSwiftBridge.h
        platform/graphics/PixelFormat.h
        platform/graphics/PlatformVideoColorPrimaries.h
        platform/graphics/PlatformVideoMatrixCoefficients.h
        platform/graphics/PlatformVideoTransferCharacteristics.h
        platform/graphics/RenderingMode.h
        platform/graphics/ShadowBlurSwiftBridge.h
        platform/graphics/ShareableBitmapSwiftBridge.h
        platform/graphics/VPCodecConfigurationRecord.h
        platform/graphics/VideoCodecParameterTypes.h
        platform/graphics/WindRule.h
        platform/graphics/filters/FilterEffectView.h
        platform/graphics/filters/FilterGraphicsBridge.h
        platform/graphics/filters/FilterRenderingMode.h
        platform/graphics/filters/FilterSwiftBridge.h
        platform/graphics/filters/ParallelRowsDispatch.h
        platform/graphics/filters/parameters/FEBlendParameters.h
        platform/graphics/filters/parameters/FEColorMatrixParameters.h
        platform/graphics/filters/parameters/FEComponentTransferParameters.h
        platform/graphics/filters/parameters/FECompositeParameters.h
        platform/graphics/filters/parameters/FEConvolveMatrixParameters.h
        platform/graphics/filters/parameters/FEDisplacementMapParameters.h
        platform/graphics/filters/parameters/FEDropShadowParameters.h
        platform/graphics/filters/parameters/FEFloodParameters.h
        platform/graphics/filters/parameters/FEGaussianBlurParameters.h
        platform/graphics/filters/parameters/FEImageParameters.h
        platform/graphics/filters/parameters/FELightingParameters.h
        platform/graphics/filters/parameters/FEMorphologyParameters.h
        platform/graphics/filters/parameters/FEOffsetParameters.h
        platform/graphics/filters/parameters/FETurbulenceParameters.h
        platform/graphics/filters/parameters/LightSourceParameters.h
        platform/graphics/filters/skia/FilterSkiaBridge.h
        platform/graphics/iso/ISOParseResults.h
        platform/graphics/transforms/AffineTransform.h
        platform/network/CacheValidation.h
        platform/network/FormDataBuilder.h
        platform/network/HTTPParsers.h
        platform/network/ParsedContentRange.h
        rendering/CSSFilterRendererView.h
        svg/graphics/filters/SVGFilterRendererView.h)
    if (ENABLE_VIDEO)
        # The media player's and the tracks' Swift clients (MediaPlayer.h, *TrackPrivate.h), which the GPU process's media
        # Swift (GPU_PROCESS_MEDIA_SWIFT) implements, and the headers they import one by one. WebCore's Swift sees only the
        # feature defines it is given (as ENABLE_MEDIA_STREAM above); the adapters' other conditions (the CDMs, data cues,
        # wireless playback) are off on GTK and WPE, in their C++ too.
        webkit_target_add_swift_options(WebCore "-D ENABLE_VIDEO")
        target_sources(WebCore PRIVATE
            ${WEBCORE_DIR}/platform/SwiftDelegateBox.swift
            ${WEBCORE_DIR}/platform/graphics/SwiftMediaPlayerClientAdapter.swift
            ${WEBCORE_DIR}/platform/graphics/TrackPrivateClientSwiftAdapters.swift
        )
        list(APPEND _webcore_swift_core_submodules
            platform/SharedBuffer.h

            platform/graphics/AudioTrackPrivate.h
            platform/graphics/InbandTextTrackPrivate.h
            platform/graphics/MediaPlayer.h
            platform/graphics/MediaTimeUpdateData.h
            platform/graphics/VideoTrackPrivate.h
            # SharedBuffer's JSC types: a reference type (SWIFT_BASE_CLASS_ANNOTATIONS) needs a reachable definition.
            ${JavaScriptCore_PRIVATE_HEADERS_DIR}/ArrayBuffer.h
            ${JavaScriptCore_PRIVATE_HEADERS_DIR}/BufferMemoryHandle.h)
    endif ()
    # The security policy checks, which the C++ that includes WebCore-Swift.h calls on every port; the headers they import
    # one by one; and the security policy types the CSP and HTTP header Swift reads, and the response CacheValidation.swift
    # reads, whose header is the network backend's.
    target_sources(WebCore PRIVATE
        ${WEBCORE_DIR}/Modules/fetch/FetchHeaders.swift
        ${WEBCORE_DIR}/dom/SecurityContext.swift
        ${WEBCORE_DIR}/html/PermissionsPolicy.swift
        ${WEBCORE_DIR}/loader/CrossOriginAccessControl.swift
        ${WEBCORE_DIR}/loader/CrossOriginEmbedderPolicy.swift
        ${WEBCORE_DIR}/loader/CrossOriginOpenerPolicy.swift
        ${WEBCORE_DIR}/loader/CrossOriginPreflightResultCache.swift
        ${WEBCORE_DIR}/loader/DocumentIsolationPolicy.swift
        ${WEBCORE_DIR}/loader/IntegrityPolicy.swift
        ${WEBCORE_DIR}/loader/OriginAgentClusterPolicy.swift
        ${WEBCORE_DIR}/loader/ResourceCryptographicDigest.swift
        ${WEBCORE_DIR}/loader/SubresourceIntegrity.swift
        ${WEBCORE_DIR}/page/SecurityPolicy.swift
        ${WEBCORE_DIR}/platform/network/ResourceResponseBase.swift
        ${WEBCORE_DIR}/platform/network/TimingAllowOrigin.swift
    )
    # The content rule list compiler and matcher, and the resource monitor over them; the headers they import one
    # by one.
    if (ENABLE_CONTENT_EXTENSIONS)
        target_sources(WebCore PRIVATE
            ${WEBCORE_DIR}/contentextensions/CombinedURLFilters.swift
            ${WEBCORE_DIR}/contentextensions/CompilerVectors.swift
            ${WEBCORE_DIR}/contentextensions/ContentExtension.swift
            ${WEBCORE_DIR}/contentextensions/ContentExtensionActions.swift
            ${WEBCORE_DIR}/contentextensions/ContentExtensionCompiler.swift
            ${WEBCORE_DIR}/contentextensions/ContentExtensionError.swift
            ${WEBCORE_DIR}/contentextensions/ContentExtensionParser.swift
            ${WEBCORE_DIR}/contentextensions/ContentExtensionRule.swift
            ${WEBCORE_DIR}/contentextensions/ContentExtensionsBackend.swift
            ${WEBCORE_DIR}/contentextensions/ContentExtensionsTesting.swift
            ${WEBCORE_DIR}/contentextensions/ContentRuleListCollection.swift
            ${WEBCORE_DIR}/contentextensions/DFA.swift
            ${WEBCORE_DIR}/contentextensions/DFABytecodeCompiler.swift
            ${WEBCORE_DIR}/contentextensions/DFABytecodeInterpreter.swift
            ${WEBCORE_DIR}/contentextensions/DFACombiner.swift
            ${WEBCORE_DIR}/contentextensions/DFAMinimizer.swift
            ${WEBCORE_DIR}/contentextensions/HashTableSlots.swift
            ${WEBCORE_DIR}/contentextensions/MutableRangeList.swift
            ${WEBCORE_DIR}/contentextensions/NFA.swift
            ${WEBCORE_DIR}/contentextensions/NFAToDFA.swift
            ${WEBCORE_DIR}/contentextensions/OrderedIntegerSet.swift
            ${WEBCORE_DIR}/contentextensions/RegularExpressionSyntaxParser.swift
            ${WEBCORE_DIR}/contentextensions/SerializedNFA.swift
            ${WEBCORE_DIR}/contentextensions/StateTable.swift
            ${WEBCORE_DIR}/contentextensions/Term.swift
            ${WEBCORE_DIR}/contentextensions/URLFilterParser.swift
            ${WEBCORE_DIR}/loader/ResourceLoadInfo.swift
            ${WEBCORE_DIR}/loader/ResourceMonitor.swift
            ${WEBCORE_DIR}/loader/ResourceMonitorChecker.swift
            ${WEBCORE_DIR}/loader/ResourceMonitorCheckerEligibilityCallbackHolder.swift
            ${WEBCORE_DIR}/loader/ResourceMonitorCheckerRuleListState.swift
            ${WEBCORE_DIR}/loader/ResourceMonitorPersistence.swift
            ${WEBCORE_DIR}/loader/ResourceMonitorThrottler.swift
            ${WEBCORE_DIR}/loader/ResourceMonitorThrottlerAccessCallbackHolder.swift
            ${WEBCORE_DIR}/loader/ResourceMonitorThrottlerClearCallbackHolder.swift
        )
        list(APPEND _webcore_swift_core_submodules
            contentextensions/CompiledContentExtension.h
            contentextensions/ContentExtension.h
            contentextensions/ContentExtensionActions.h
            contentextensions/ContentExtensionCompiler.h
            contentextensions/ContentExtensionError.h
            contentextensions/ContentExtensionParser.h
            contentextensions/ContentExtensionsBackend.h
            contentextensions/ContentExtensionsSwiftTypes.h
            contentextensions/ContentExtensionsTesting.h
            contentextensions/ContentRuleListCollection.h
            contentextensions/ContentRuleListMatchedRule.h
            contentextensions/ContentRuleListResults.h
            contentextensions/DFABytecode.h

            loader/ResourceLoadInfo.h
            loader/ResourceMonitor.h
            loader/ResourceMonitorChecker.h
            loader/ResourceMonitorPersistence.h
            loader/ResourceMonitorThrottlerHolder.h

            # JSC::Yarr::RegularExpression, which ContentExtensionsBackend.swift imports as
            # JavaScriptCore_Private.Cxx.RegularExpression where JavaScriptCore_Private is a module (the Apple ports).
            "${JavaScriptCore_PRIVATE_FRAMEWORK_HEADERS_DIR}/JavaScriptCore/RegularExpression.h"
        )
        if (NOT WIN32)
            # The resource monitors' block-taking calls onto the main thread and their throttler's work queue, which
            # MainThreadBlocks.h and ResourceMonitorThrottlerHolder.cpp have on the Apple ports only; built with blocks
            # (below), as ThreadedScrollingTree.cpp is.
            list(APPEND WebCore_SWIFT_INTEROP_SOURCES loader/ResourceMonitorDispatch.cpp)
            list(APPEND _webcore_swift_core_submodules loader/ResourceMonitorDispatch.h)
        endif ()
    endif ()
    # Private Click Measurement's parsing and validity checks, which PrivateClickMeasurement.cpp (in
    # _webcore_swift_interop_sources_not_apple) calls on every port; its Cocoa half (PrivateClickMeasurementCocoa.swift)
    # stays Apple's. The headers it imports one by one.
    target_sources(WebCore PRIVATE ${WEBCORE_DIR}/loader/PrivateClickMeasurement.swift)
    list(APPEND _webcore_swift_core_submodules
        loader/AttributionSecondsUntilSendData.h
        loader/AttributionTimeToSendData.h
        loader/AttributionTriggerData.h
        loader/EphemeralNonce.h
        loader/PCMTokens.h
        loader/PrivateClickMeasurement.h
        loader/PrivateClickMeasurementSwift.h

        platform/RegistrableDomain.h
    )
    # The IndexedDB server's and the service worker server's Swift (WebCore_Private.Core.<header> imports), whose headers
    # the Apple ports' framework umbrella gives as submodules.
    list(APPEND _webcore_swift_core_submodules
        Modules/indexeddb/IDBDatabaseIdentifier.h
        Modules/indexeddb/IDBIndexIdentifier.h
        Modules/indexeddb/IDBKeyPath.h
        Modules/indexeddb/IDBObjectStoreIdentifier.h

        Modules/indexeddb/server/IDBConnectionToClientDelegate.h

        Modules/indexeddb/shared/IDBDatabaseConnectionIdentifier.h
        Modules/indexeddb/shared/IDBDatabaseNameAndVersion.h
        Modules/indexeddb/shared/IDBGetAllRecordsData.h
        Modules/indexeddb/shared/IDBGetRecordData.h
        Modules/indexeddb/shared/IDBIterateCursorData.h
        Modules/indexeddb/shared/IDBOpenRequestData.h
        Modules/indexeddb/shared/IDBRequestData.h
        Modules/indexeddb/shared/IDBResultData.h

        dom/ExceptionData.h

        loader/FetchOptions.h

        page/ClientOrigin.h
        page/SecurityOriginData.h

        platform/ProcessIdentifier.h
        platform/ScriptExecutionContextIdentifier.h

        workers/WorkerThreadMode.h

        workers/service/ServiceWorkerClientData.h
        workers/service/ServiceWorkerContextData.h
        workers/service/ServiceWorkerJobData.h
        workers/service/ServiceWorkerJobDataIdentifier.h
        workers/service/ServiceWorkerRegistrationData.h
        workers/service/ServiceWorkerRegistrationKey.h
        workers/service/ServiceWorkerRoute.h
        workers/service/ServiceWorkerTypes.h

        workers/service/background-fetch/BackgroundFetchEngine.h

        workers/service/server/SWOriginStore.h
        workers/service/server/SWRegistrationStore.h
        workers/service/server/SWServer.h
        workers/service/server/SWServerJobQueue.h
        workers/service/server/SWServerRegistration.h
        workers/service/server/SWServerToContextConnection.h
        workers/service/server/SWServerWorker.h
    )
    list(APPEND WebCore_SWIFT_INTEROP_SOURCES ${WebCore_SECURITY_POLICIES_SWIFT_INTEROP_SOURCES})
    list(APPEND _webcore_swift_core_submodules loader/SecurityPoliciesSwiftTypes.h platform/network/ResourceResponseBase.h
        dom/Exception.h dom/ExceptionCode.h dom/OriginKeyed.h dom/SandboxFlags.h Modules/fetch/FetchHeadersGuard.h
        loader/CrossOriginAccessControl.h loader/CrossOriginEmbedderPolicy.h loader/CrossOriginEmbedderPolicyValue.h
        loader/CrossOriginOpenerPolicy.h loader/DocumentIsolationPolicy.h loader/FrameLoaderTypes.h loader/IntegrityPolicy.h
        loader/ResourceCryptographicDigest.h page/SecurityOrigin.h page/SecurityPolicy.h platform/network/HTTPHeaderMap.h
        platform/network/HTTPStatusCodes.h platform/network/StoredCredentialsPolicy.h)
    if (USE_CURL)
        list(APPEND _webcore_swift_core_submodules platform/network/curl/ResourceResponse.h)
    elseif (PORT STREQUAL "GTK" OR PORT STREQUAL "WPE")
        # USE(SOUP) (PlatformUse.h); their PlatformGTK.cmake and PlatformWPE.cmake include platform/Soup.cmake.
        list(APPEND _webcore_swift_core_submodules platform/network/soup/ResourceResponse.h)
    endif ()
    string(APPEND _webcore_swift_modules
        "    explicit module ContentSecurityPolicySwift {\n"
        "        header \"${WEBCORE_DIR}/page/csp/ContentSecurityPolicySwift.h\"\n"
        "        requires cplusplus\n"
        "        export *\n"
        "    }\n"
        "    explicit module HTTPHeaderParsersTypes {\n"
        "        header \"${WEBCORE_DIR}/platform/network/HTTPHeaderParsersTypes.h\"\n"
        # LinkHeader.swift's return type, which the Apple ports' Swift sees through the framework's umbrella.
        "        header \"${WEBCORE_DIR}/loader/LinkHeader.h\"\n"
        "        requires cplusplus\n"
        "        export *\n"
        "    }\n")
    list(APPEND WebCore_SWIFT_INTEROP_SOURCES ${_webcore_swift_interop_sources_not_apple})
    list(APPEND WebCore_SWIFT_INTEROP_SOURCES ${_webcore_swift_interop_sources_all_ports})
    list(REMOVE_DUPLICATES WebCore_SWIFT_INTEROP_SOURCES)
    # The CSS parser's entry into Swift, and the unit-name lookup CSSParserToken::stringToUnitType calls.
    list(APPEND _webcore_swift_core_submodules css/parser/CSSParserSwiftState.h css/parser/CSSParserEnum.h css/parser/CSSAtRuleID.h)
    # The CSS selector, rule-feature, and query headers WebCore's Swift imports.
    list(APPEND _webcore_swift_core_submodules
        css/CSSSelectorDOMAccessors.h
        css/CSSSelectorList.h
        css/CSSSelectorSwiftInterop.h
        css/SelectorFilter.h
        css/query/ContainerQuery.h
        css/query/GenericMediaQueryTypes.h
        css/query/MediaQuery.h
        dom/SpaceSplitString.h
        style/PropertyAllowlist.h
        style/RuleData.h
        style/RuleFeature.h
    )
    list(APPEND _webcore_swift_core_submodules
        css/CSSOMSwiftInterop.h
        css/CSSRegisteredCounterStyle.h
        css/CSSCounterStyleDescriptors.h
        css/CSSCounterStyleRegistry.h
        css/CSSCounterStyleRule.h
        css/CSSFontPaletteValuesRule.h
        css/CSSKeyframeRule.h
        css/CSSMarkup.h
        css/CSSNamespaceRule.h
        css/CSSPageDescriptors.h
        css/CSSPositionTryDescriptors.h
        css/CSSPositionTryRule.h
        css/CSSPropertyInitialValues.h
        css/CSSRule.h
        css/CSSStyleDeclaration.h
        css/CSSStyleProperties.h
        css/CSSViewTransitionRule.h
        css/IsImportant.h
        css/MutableStyleProperties.h
        css/PropertySetCSSDescriptors.h
        css/StyleProperties.h
        css/StylePropertiesInlines.h
        css/StylePropertyShorthand.h
        css/StyleRule.h
        css/StyleSheetContents.h
        css/values/CSSSerializationContext.h
        platform/graphics/ColorSerialization.h
        platform/graphics/FontPaletteValues.h
        platform/text/WritingMode.h)
    set(_webcore_swift_core_submodule_headers_StyleSheetContents
        css/StyleRuleImport.h

        loader/cache/CachedCSSStyleSheet.h
    )
    list(REMOVE_DUPLICATES _webcore_swift_core_submodules)

    # The DOM headers TextEncodingDOM.swift imports.
    list(APPEND _webcore_swift_core_submodules dom/TextDecoder.h dom/TextDecoderStreamDecoder.h dom/TextEncoderStreamEncoder.h)

    list(APPEND WebCore_SWIFT_INTEROP_SOURCES html/parser/HTMLPreloadScanner.cpp)
    list(APPEND _webcore_swift_core_submodules
        html/parser/HTMLResourcePreloader.h html/parser/CSSPreloadScanner.h html/parser/HTMLPreloadScanner.h
        html/HTMLImageElement.h loader/LinkLoader.h)
    list(APPEND _webcore_swift_core_submodules loader/TextResourceDecoder.h)
    target_sources(WebCore PRIVATE
        ${WEBCORE_DIR}/platform/image-decoders/ImageDecoderCore.swift
        ${WEBCORE_DIR}/platform/image-decoders/ImageDecoderFrameCache.swift
        ${WEBCORE_DIR}/platform/image-decoders/ImageFrameBuffer.swift
        ${WEBCORE_DIR}/platform/image-decoders/bmp/BMPImageDecoder.swift
        ${WEBCORE_DIR}/platform/image-decoders/bmp/BMPImageReader.swift
        ${WEBCORE_DIR}/platform/image-decoders/gif/GIFImageDecoder.swift
        ${WEBCORE_DIR}/platform/image-decoders/gif/GIFImageReader.swift
        ${WEBCORE_DIR}/platform/image-decoders/ico/ICODirectory.swift
        ${WEBCORE_DIR}/platform/image-decoders/ico/ICOImageDecoder.swift
        ${WEBCORE_DIR}/platform/image-decoders/jpeg/JPEGImageDecoder.swift
        ${WEBCORE_DIR}/platform/image-decoders/png/PNGAnimation.swift
        ${WEBCORE_DIR}/platform/image-decoders/png/PNGImageDecoder.swift
        ${WEBCORE_DIR}/platform/image-decoders/png/PNGImageReader.swift
        ${WEBCORE_DIR}/platform/image-decoders/webp/WEBPImageDecoder.swift
    )
    if (USE_JPEGXL)
        target_sources(WebCore PRIVATE ${WEBCORE_DIR}/platform/image-decoders/jpegxl/JPEGXLImageDecoder.swift)
    endif ()
    if (USE_AVIF)
        target_sources(WebCore PRIVATE ${WEBCORE_DIR}/platform/image-decoders/avif/AVIFImageDecoder.swift)
    endif ()
    list(APPEND _webcore_swift_core_submodules platform/graphics/ImageBackingStore.h)
    set(_webcore_swift_image_decoder_sources platform/image-decoders/SwiftImageDecoder.cpp)
    list(REMOVE_ITEM WebCore_SOURCES ${_webcore_swift_image_decoder_sources})
    list(APPEND WebCore_SWIFT_INTEROP_SOURCES ${_webcore_swift_image_decoder_sources})
    string(APPEND _webcore_swift_modules
        "    explicit module ImageDecoderSwiftTypes {\n"
        "        header \"${WEBCORE_DIR}/platform/image-decoders/ImageDecoderSwiftTypes.h\"\n"
        "        requires cplusplus\n"
        "        export *\n"
        "    }\n")
    if (ENABLE_MODEL_ELEMENT)
        webkit_target_add_swift_options(WebCore "-D ENABLE_MODEL_ELEMENT")
    endif ()
    webkit_target_add_swift_options(WebCore
        "-library-level spi"
        # For the vendored SIMD operations in SIMD*.swift, until the standard library has them.
        "-enable-experimental-feature BuiltinModule"
        # As WebCore.xcconfig: C++ member functions defined in Swift (@cxx @implementation).
        "-enable-experimental-feature CxxImplementation"
        # As WebCore.xcconfig: the scroll physics' Swift takes C++ values as @_addressable parameters.
        "-enable-experimental-feature AddressableParameters"
        # As WebCore.xcconfig: Swift that implements C++ members with @cxx @implementation.
        # Apple applies these to every Swift target; WebCore's Swift is written against them.
        ${WEBKIT_SWIFT_EXPERIMENTAL_FEATURE_FLAGS}
        ${WEBKIT_SWIFT_MEMORY_SAFETY_FLAGS}
        "-Xcc -fmodule-map-file=${WTF_HEADERS_DIR}/module.modulemap"
        # As WebCore.xcconfig: the C++ is built without exceptions, and without -fno-exceptions and
        # -fignore-exceptions the C++ inline functions the Swift calls carry an exception personality and
        # cleanups, and LLVM does not inline them into it. -O2 rather than the importer's -Os for that C++,
        # and jump threading for state machines written as a switch in a loop. Debug leaves that C++
        # unoptimized, as it leaves WebCore's C++: Swift's -Onone pipeline does not remove the ARC markers
        # clang's optimized code generation emits.
        "-Xcc -fno-exceptions"
        "-Xcc -fignore-exceptions"
        "$<$<AND:$<COMPILE_LANGUAGE:Swift>,$<NOT:$<CONFIG:Debug>>>:SHELL:-Xcc -O2>"
        "-Xllvm -enable-dfa-jump-thread"
        # SwiftArrayPropertyOpt keeps one basic-block bit per level of a loop nest, and a recursive tree's
        # destruction inlined level by level nests deeper than it has bits: with assertions on, the frontend
        # aborts with "too many/large bit fields allocated in function" (SILBitfield.h).
        "-Xllvm -sil-disable-pass=array-property-opt"
        # As WebCore.xcconfig: Swift zero-initializes a C++ type with no default constructor and only warns
        # that this is deprecated; such a value can hold a null pointer the type never allows.
        "-Werror DeprecatedDeclaration"
        # As WebCore.xcconfig: Swift that holds C++ state must not let it reach another thread. Several of the
        # diagnostics that catch that are warnings in Swift 6 mode outside any diagnostic group, so warnings are
        # errors too (SWIFT_TREAT_WARNINGS_AS_ERRORS).
        "-Werror SendableClosureCaptures"
        -warnings-as-errors
        # See the FIXME on UnusedImportAccess in WebKitSwiftFlags.cmake.
        "-Wwarning UnusedImportAccess"
        ${WebCore_PLATFORM_SWIFT_CLANG_FLAG_PAIRS}
    )
    if (WIN32)
        # With the MSVC STL, std::optional's operator* is a member of a base class, which Swift calls through a thunk it
        # synthesizes. Cross-module optimization serializes that thunk into WebCore's Swift module, where WebKit's Swift,
        # which calls the same thunk, cannot deserialize it ("broken by a context change"). With Swift 6.5-dev on
        # Windows, one public function that dereferences a std::optional<unsigned> is enough. -Xfrontend -disable-cmo
        # does not do it: the driver's -enable-default-cmo comes after it.
        webkit_target_add_swift_options(WebCore -disable-cmo)
    endif ()
    # The scroll physics' Swift is compiled under the conditions of the C++ it replaced: wheel event phases with
    # ENABLE(ASYNC_SCROLLING) or ENABLE(KINETIC_SCROLLING), which PlatformEnableGlib.h and PlatformEnablePlayStation.h
    # turn on with asynchronous scrolling, and GTK's always.
    if (ENABLE_ASYNC_SCROLLING)
        webkit_target_add_swift_options(WebCore "-D ENABLE_ASYNC_SCROLLING")
    endif ()
    if (ENABLE_ASYNC_SCROLLING OR PORT STREQUAL "GTK")
        webkit_target_add_swift_options(WebCore "-D ENABLE_KINETIC_SCROLLING")
    endif ()
    if (ENABLE_SMOOTH_SCROLLING)
        webkit_target_add_swift_options(WebCore "-D ENABLE_SMOOTH_SCROLLING")
    endif ()
    # The scrolling thread, which PlatformEnableGlib.h turns on with coordinated graphics and PlayStation's options set.
    if (ENABLE_SCROLLING_THREAD OR ((PORT STREQUAL "GTK" OR PORT STREQUAL "WPE") AND USE_COORDINATED_GRAPHICS))
        webkit_target_add_swift_options(WebCore "-D ENABLE_SCROLLING_THREAD")
    endif ()
    if (CMAKE_SYSTEM_PROCESSOR MATCHES "x86_64|AMD64|amd64")
        webkit_target_add_swift_options(WebCore ${WEBKIT_SWIFT_X86_64_SIMD_FLAGS})
    endif ()
    # No -Xcc -I for WebCore's include directories: swiftc gives its -I paths, which CMake sets from
    # them, to the clang importer too, and repeating them overflows Windows' 32K command line.
    WEBKIT_SWIFT_LTO_OUTSIDE_DEBUG(WebCore)

    # The WebCore_Private submodules WebCore's Swift imports. Apple platforms get them from
    # WebCore_Private.modulemap, a framework module over PrivateHeaders, which the other ports do not
    # build; here each names its header in the source tree. The headers imported one by one
    # (`WebCore_Private.Core.Element` and so on) are each a submodule of Core, as in the framework's
    # umbrella map.
    # The tree builder (HTMLTreeBuilder.swift, HTMLConstructionSite.swift, HTMLElementStack.swift), which
    # HTMLDocumentParser.cpp drives through WebCore-Swift.h; the selector parser's CSSSelector.h; the transform
    # blending's StylePrimitiveNumericTypes+Blending.h.
    list(APPEND WebCore_SWIFT_INTEROP_SOURCES html/parser/HTMLDocumentParser.cpp)
    list(APPEND _webcore_swift_core_submodules
        css/CSSSelector.h dom/Comment.h dom/CustomElementRegistry.h dom/DocumentFragment.h dom/DocumentType.h
        dom/ElementInlines.h dom/ExceptionOr.h html/HTMLDocument.h html/parser/HTMLDocumentParser.h
        html/HTMLFormElement.h html/HTMLHtmlElement.h html/HTMLMaybeFormAssociatedCustomElement.h
        html/parser/HTMLParserOptions.h html/HTMLScriptElement.h html/HTMLTemplateElement.h
        html/parser/HTMLTreeBuilderSwiftSupport.h html/HTMLUnknownElement.h bindings/js/JSCustomElementInterface.h
        dom/ProcessingInstruction.h ${WebCore_DERIVED_SOURCES_DIR}/Settings.h dom/ShadowRoot.h
        style/values/primitives/StylePrimitiveNumericTypes+Blending.h)
    if (ENABLE_WEB_AUDIO)
        # The audio DSP's Swift (WebCore_AUDIO_DSP_SWIFT_SOURCES): its boundary types, and BiquadKernel.swift takes
        # the filter's type.
        list(APPEND _webcore_swift_core_submodules Modules/webaudio/BiquadFilterType.h)
        string(APPEND _webcore_swift_modules
            "    explicit module AudioDSPBoundaryTypes {\n"
            "        header \"${WEBCORE_DIR}/platform/audio/AudioDSPBoundaryTypes.h\"\n"
            "        export *\n"
            "    }\n")
    endif ()
    # The WebGPU DOM's Swift (WebCore_WEBGPU_DOM_SWIFT_SOURCES): the headers it imports one by one.
    list(APPEND _webcore_swift_core_submodules
        Modules/WebGPU/GPU.h
        Modules/WebGPU/GPUAdapter.h
        Modules/WebGPU/GPUAdapterInfo.h
        Modules/WebGPU/GPUAddressMode.h
        Modules/WebGPU/GPUBindGroup.h
        Modules/WebGPU/GPUBindGroupLayout.h
        Modules/WebGPU/GPUBindGroupLayoutEntry.h
        Modules/WebGPU/GPUBlendComponent.h
        Modules/WebGPU/GPUBlendFactor.h
        Modules/WebGPU/GPUBlendOperation.h
        Modules/WebGPU/GPUBlendState.h
        Modules/WebGPU/GPUBuffer.h
        Modules/WebGPU/GPUBufferBindingLayout.h
        Modules/WebGPU/GPUBufferBindingType.h
        Modules/WebGPU/GPUBufferDescriptor.h
        Modules/WebGPU/GPUBufferUsage.h
        Modules/WebGPU/GPUCanvasAlphaMode.h
        Modules/WebGPU/GPUCanvasToneMappingMode.h
        Modules/WebGPU/GPUColorTargetState.h
        Modules/WebGPU/GPUColorWrite.h
        Modules/WebGPU/GPUCommandEncoder.h
        Modules/WebGPU/GPUCommandEncoderDescriptor.h
        Modules/WebGPU/GPUCompareFunction.h
        Modules/WebGPU/GPUCompilationInfo.h
        Modules/WebGPU/GPUCompilationMessage.h
        Modules/WebGPU/GPUCompilationMessageType.h
        Modules/WebGPU/GPUCompositorIntegration.h
        Modules/WebGPU/GPUComputePassEncoder.h
        Modules/WebGPU/GPUCullMode.h
        Modules/WebGPU/GPUDepthStencilState.h
        Modules/WebGPU/GPUDescriptorJSON.h
        Modules/WebGPU/GPUDevice.h
        Modules/WebGPU/GPUDeviceLostInfo.h
        Modules/WebGPU/GPUDeviceLostReason.h
        Modules/WebGPU/GPUDrawElementImageDestination.h
        Modules/WebGPU/GPUDrawElementImageSource.h
        Modules/WebGPU/GPUError.h
        Modules/WebGPU/GPUErrorFilter.h
        Modules/WebGPU/GPUExternalTexture.h
        Modules/WebGPU/GPUExternalTextureBindingLayout.h
        Modules/WebGPU/GPUFeatureName.h
        Modules/WebGPU/GPUFilterMode.h
        Modules/WebGPU/GPUFragmentState.h
        Modules/WebGPU/GPUFrontFace.h
        Modules/WebGPU/GPULoadOp.h
        Modules/WebGPU/GPUMapMode.h
        Modules/WebGPU/GPUMipmapFilterMode.h
        Modules/WebGPU/GPUMultisampleState.h
        Modules/WebGPU/GPUPipelineLayout.h
        Modules/WebGPU/GPUPowerPreference.h
        Modules/WebGPU/GPUPresentationContext.h
        Modules/WebGPU/GPUPresentationContextDescriptor.h
        Modules/WebGPU/GPUPrimitiveState.h
        Modules/WebGPU/GPUPrimitiveTopology.h
        Modules/WebGPU/GPUQuerySet.h
        Modules/WebGPU/GPUQuerySetDescriptor.h
        Modules/WebGPU/GPUQueryType.h
        Modules/WebGPU/GPUQueue.h
        Modules/WebGPU/GPURenderBundle.h
        Modules/WebGPU/GPURenderBundleEncoder.h
        Modules/WebGPU/GPURenderPassEncoder.h
        Modules/WebGPU/GPURequestAdapterOptions.h
        Modules/WebGPU/GPUSampler.h
        Modules/WebGPU/GPUSamplerBindingLayout.h
        Modules/WebGPU/GPUSamplerBindingType.h
        Modules/WebGPU/GPUSamplerDescriptor.h
        Modules/WebGPU/GPUShaderStage.h
        Modules/WebGPU/GPUStencilFaceState.h
        Modules/WebGPU/GPUStencilOperation.h
        Modules/WebGPU/GPUStorageTextureAccess.h
        Modules/WebGPU/GPUStorageTextureBindingLayout.h
        Modules/WebGPU/GPUStoreOp.h
        Modules/WebGPU/GPUSupportedFeatures.h
        Modules/WebGPU/GPUSupportedLimits.h
        Modules/WebGPU/GPUTexture.h
        Modules/WebGPU/GPUTextureAspect.h
        Modules/WebGPU/GPUTextureBindingLayout.h
        Modules/WebGPU/GPUTextureDimension.h
        Modules/WebGPU/GPUTextureFormat.h
        Modules/WebGPU/GPUTextureSampleType.h
        Modules/WebGPU/GPUTextureUsage.h
        Modules/WebGPU/GPUTextureView.h
        Modules/WebGPU/GPUTextureViewDescriptor.h
        Modules/WebGPU/GPUTextureViewDimension.h
        Modules/WebGPU/GPUUncapturedErrorEvent.h
        Modules/WebGPU/GPUUncapturedErrorEventInit.h
        Modules/WebGPU/GPUVertexAttribute.h
        Modules/WebGPU/GPUVertexFormat.h
        Modules/WebGPU/GPUVertexStepMode.h
        Modules/WebGPU/WebGPU.h
        Modules/WebGPU/WebGPUColorTargetState.h
        Modules/WebGPU/WebGPUCppAPI.h
        Modules/WebGPU/WebGPUDepthStencilState.h
        Modules/WebGPU/WebGPUDeviceLostInfo.h
        Modules/WebGPU/WebGPUPredefinedColorSpace.h
        Modules/WebGPU/WebGPUSupportedLimits.h

        platform/graphics/ImageBuffer.h
        platform/graphics/PixelFormat.h
    )
    # The RenderLayer subsystem's Swift imports WebCore_Private whole, as the Apple ports' umbrella has every private
    # header: here the headers it needs are one non-explicit submodule, which `internal import WebCore_Private` sees.
    string(APPEND _webcore_swift_modules
        "    module RenderLayerSwiftImports {\n"
        "        header \"${WEBCORE_DIR}/rendering/RenderLayerSwiftImports.h\"\n"
        "        requires cplusplus\n"
        "        export *\n"
        "    }\n")
    # WebKit's Swift imports this module too (one WebCore_Private, as the Apple ports' framework has: WebKit's Swift
    # loads WebCore's Swift module, which needs this one): the WebCore headers WebKit's Swift names through
    # `import WebCore_Private` (WebBackForwardList.swift, the generated serializers' C++ enums, SwiftCoding.swift), one
    # non-explicit submodule.
    string(APPEND _webcore_swift_modules "    module WebKitSwiftImports {\n")
    foreach (_h IN ITEMS page/DiagnosticLoggingKeys.h page/DiagnosticLoggingClient.h editing/TextGranularity.h
            platform/StyleAppearance.h platform/graphics/GraphicsTypes.h
            platform/graphics/filters/parameters/FEColorMatrixParameters.h
            platform/graphics/filters/parameters/FEComponentTransferParameters.h
            platform/graphics/filters/parameters/FECompositeParameters.h
            platform/graphics/filters/parameters/FEConvolveMatrixParameters.h
            platform/graphics/filters/parameters/FEDisplacementMapParameters.h
            platform/graphics/filters/parameters/FEMorphologyParameters.h
            platform/graphics/filters/parameters/FETurbulenceParameters.h platform/graphics/ImageBufferFormat.h
            platform/graphics/ImageBufferResourceLimits.h platform/mediastream/MediaConstraintsEvaluation.h)
        string(APPEND _webcore_swift_modules "        header \"${WEBCORE_DIR}/${_h}\"\n")
    endforeach ()
    string(APPEND _webcore_swift_modules
        "        requires cplusplus\n"
        "        export *\n"
        "    }\n")
    if (USE_SWIFT_EMBEDDED)
        # The main executor of MainActorEmbedded.swift.
        list(APPEND _webcore_swift_core_submodules platform/SwiftEmbeddedMainExecutor.h)
    endif ()
    list(REMOVE_DUPLICATES _webcore_swift_core_submodules)
    # Every submodule, imported by WebCorePrivateSubmoduleImports.h below.
    string(REGEX MATCHALL "\n    (explicit )?module [A-Za-z0-9_]+ {" _webcore_swift_submodule_decls "\n${_webcore_swift_modules}")
    set(_webcore_swift_module_imports "    module PlatformExportMacros {")
    list(APPEND _webcore_swift_module_imports ${_webcore_swift_submodule_decls})
    list(TRANSFORM _webcore_swift_module_imports REPLACE "^.*module ([A-Za-z0-9_]+) {$" "#pragma clang module import WebCore_Private.\\1\n")

    if (_webcore_swift_core_submodules)
        string(APPEND _webcore_swift_modules "    module Core {\n")
        foreach (_h IN LISTS _webcore_swift_core_submodules)
            if (NOT IS_ABSOLUTE "${_h}")
                set(_h "${WEBCORE_DIR}/${_h}")
            endif ()
            get_filename_component(_name "${_h}" NAME_WE)
            # A submodule name is an identifier: StylePrimitiveNumericTypes+Blending.h is ..._Blending.
            string(MAKE_C_IDENTIFIER "${_name}" _name)
            # A header named Type+Category.h is the submodule Type_Category, as in the framework's umbrella map.
            string(REPLACE "+" "_" _name "${_name}")
            list(APPEND _webcore_swift_module_imports "#pragma clang module import WebCore_Private.Core.${_name}\n")
            string(APPEND _webcore_swift_modules
                "        explicit module ${_name} {\n"
                "            header \"${_h}\"\n")
            # Headers a submodule needs besides its own, set as _webcore_swift_core_submodule_headers_<name>.
            foreach (_extra IN LISTS _webcore_swift_core_submodule_headers_${_name})
                string(APPEND _webcore_swift_modules "            header \"${WEBCORE_DIR}/${_extra}\"\n")
            endforeach ()
            string(APPEND _webcore_swift_modules
                "            export *\n"
                "        }\n")
        endforeach ()
        string(APPEND _webcore_swift_modules
            "        requires cplusplus\n"
            "        export *\n"
            "    }\n")
    endif ()
    set(_webcore_swift_prelude_module "")
    if (WIN32)
        # One string, so that no CMake list ";" reaches the module map.
        set(_webcore_swift_prelude_module "    module SwiftMSVCSTLPrelude {\n        header \"${WEBCORE_DIR}/platform/SwiftMSVCSTLPrelude.h\"\n        requires cplusplus\n        export *\n    }\n")
    endif ()
    set(_webcore_swift_module_dir "${CMAKE_CURRENT_BINARY_DIR}/SwiftModuleMap")
    file(WRITE "${_webcore_swift_module_dir}/module.modulemap.in"
        "module WebCore_Private [system] {\n"
        "${_webcore_swift_prelude_module}"
        "    module PlatformExportMacros {\n"
        "        header \"${WEBCORE_DIR}/platform/PlatformExportMacros.h\"\n"
        "        export *\n"
        "    }\n"
        "${_webcore_swift_modules}"
        "}\n")
    configure_file("${_webcore_swift_module_dir}/module.modulemap.in" "${_webcore_swift_module_dir}/module.modulemap" COPYONLY)
    # WebKit_Internal parses WebCore's headers as text, and WebKit's Swift loads this module's PCM with it (WebCore's
    # Swift module needs it), where the headers a submodule includes without naming them belong to that submodule:
    # WebKit_Internal's own #include of one is skipped, and its declarations are visible only once the submodule is
    # imported. WebKit_Internal imports every submodule first (WebKit's Modules/Internal/WebCoreSwiftModuleImports.h), as the
    # Apple ports' umbrella module makes every WebCore header a module.
    string(JOIN "" _webcore_swift_module_imports ${_webcore_swift_module_imports})
    file(WRITE "${_webcore_swift_module_dir}/WebCorePrivateSubmoduleImports.h.in" "${_webcore_swift_module_imports}")
    configure_file("${_webcore_swift_module_dir}/WebCorePrivateSubmoduleImports.h.in" "${_webcore_swift_module_dir}/WebCorePrivateSubmoduleImports.h" COPYONLY)

    WEBKIT_SETUP_SWIFT_AND_GENERATE_SWIFT_CPP_INTEROP_HEADER(WebCore WebCore
        "${_webcore_swift_module_dir}"
        "WebCoreSwift-Generated.h")
    if (ENABLE_WEBGL)
        add_dependencies(WebCore_SwiftGeneratedDeps WebCoreWebGL)
    endif ()

    # The owners of the image codec libraries' handles, which the image decoders' Swift imports instead of the
    # libraries' modules. A static library linked into WebCore.
    if ("CZlib" IN_LIST WEBKIT_SWIFT_IMAGE_LIBRARY_MODULES AND "CWebP" IN_LIST WEBKIT_SWIFT_IMAGE_LIBRARY_MODULES)
        add_subdirectory(platform/image-decoders/libraries)
        target_link_libraries(WebCore PRIVATE WebCoreImageCodecLibraries)
        webkit_target_add_swift_options(WebCore "-I${WebCoreImageCodecLibraries_SWIFT_MODULE_DIR}")
        add_dependencies(WebCore_SwiftGeneratedDeps WebCoreImageCodecLibraries)
    endif ()

    if (WIN32)
        # The shared importer flags declare WebCore's and PAL's exports __declspec(dllimport), as every
        # other Swift target sees them. WebCore's own Swift is in WebCore.dll, with PAL, so it references
        # them directly: through dllimport it would ask for __imp_ symbols the DLL does not import, and
        # leave the inline functions and templates of an exported class to a DLL that is itself. Undefined
        # and defined again after the shared flags, so these definitions win without a redefinition
        # warning.
        webkit_target_add_swift_options(WebCore
            "-Xcc -UWEBCORE_EXPORT" "-Xcc -DWEBCORE_EXPORT="
            "-Xcc -UPAL_EXPORT" "-Xcc -DPAL_EXPORT=")

        # WebCore links its Swift objects with the C++ linker, which needs the import libraries of the
        # Swift runtime those objects auto-link. They are in the SDK, not the toolchain that
        # -print-target-info describes.
        cmake_path(CONVERT "$ENV{SDKROOT}" TO_CMAKE_PATH_LIST _swift_sdkroot)
        if (CMAKE_SYSTEM_PROCESSOR MATCHES "ARM64|aarch64")
            set(_swift_sdk_arch aarch64)
        else ()
            set(_swift_sdk_arch x86_64)
        endif ()
        set(_swift_sdk_lib_dir "${_swift_sdkroot}/usr/lib/swift/windows/${_swift_sdk_arch}")
        if (NOT EXISTS "${_swift_sdk_lib_dir}/swiftCore.lib")
            message(FATAL_ERROR "No swiftCore.lib in ${_swift_sdk_lib_dir}; is SDKROOT set?")
        endif ()
        target_link_directories(WebCore PRIVATE "${_swift_sdk_lib_dir}")
        # The Swift driver links swiftrt.obj into every image it links; the C++ linker does not. Without it the
        # runtime never registers WebCore.dll's Swift metadata sections, so a conformance lookup (generic metadata
        # built at run time, a protocol cast) cannot find any conformance WebCore declares.
        if (NOT EXISTS "${_swift_sdk_lib_dir}/swiftrt.obj")
            message(FATAL_ERROR "No swiftrt.obj in ${_swift_sdk_lib_dir}")
        endif ()
        target_link_options(WebCore PRIVATE "${_swift_sdk_lib_dir}/swiftrt.obj")
    endif ()
endif ()

list(TRANSFORM WebCore_RENDER_LAYER_SWIFT_SOURCES PREPEND "${WEBCORE_DIR}/")
target_sources(WebCore PRIVATE ${WebCore_RENDER_LAYER_SWIFT_SOURCES})
if (USE_SWIFT_EMBEDDED)
    target_sources(WebCore PRIVATE ${WEBCORE_DIR}/platform/MainActorEmbedded.swift)
endif ()

list(TRANSFORM WebCore_SERVICE_WORKER_SWIFT_SOURCES PREPEND "${WEBCORE_DIR}/")
target_sources(WebCore PRIVATE ${WebCore_SERVICE_WORKER_SWIFT_SOURCES})

list(TRANSFORM WebCore_WEBGPU_DOM_SWIFT_SOURCES PREPEND "${WEBCORE_DIR}/")
target_sources(WebCore PRIVATE ${WebCore_WEBGPU_DOM_SWIFT_SOURCES})

if (ENABLE_MEDIA_SOURCE)
    list(TRANSFORM WebCore_MEDIA_SOURCE_SWIFT_SOURCES PREPEND "${WEBCORE_DIR}/")
    target_sources(WebCore PRIVATE ${WebCore_MEDIA_SOURCE_SWIFT_SOURCES})
endif ()

if (ENABLE_WEB_AUDIO)
    list(TRANSFORM WebCore_AUDIO_DSP_SWIFT_SOURCES PREPEND "${WEBCORE_DIR}/")
    target_sources(WebCore PRIVATE ${WebCore_AUDIO_DSP_SWIFT_SOURCES})
endif ()

WEBKIT_FRAMEWORK(WebCore)

if (WIN32)
    # WebCore links PAL's Swift objects with the C++ linker, which needs the import libraries of
    # the Swift runtime those objects auto-link. They are in the SDK, not the toolchain that
    # -print-target-info describes.
    cmake_path(CONVERT "$ENV{SDKROOT}" TO_CMAKE_PATH_LIST _swift_sdkroot)
    if (CMAKE_SYSTEM_PROCESSOR MATCHES "ARM64|aarch64")
        set(_swift_sdk_arch aarch64)
    else ()
        set(_swift_sdk_arch x86_64)
    endif ()
    set(_swift_sdk_lib_dir "${_swift_sdkroot}/usr/lib/swift/windows/${_swift_sdk_arch}")
    if (NOT EXISTS "${_swift_sdk_lib_dir}/swiftCore.lib")
        message(FATAL_ERROR "No swiftCore.lib in ${_swift_sdk_lib_dir}; is SDKROOT set?")
    endif ()
    target_link_directories(WebCore PRIVATE "${_swift_sdk_lib_dir}")
endif ()

if (DEFINED WebCore_SWIFT_INTEROP_SOURCES)
    WEBKIT_DEFINE_SUBTARGET(WebCore_SwiftInterop WebCore ${WebCore_SWIFT_INTEROP_SOURCES})
    WEBKIT_REUSE_PREFIX_HEADER(WebCore_SwiftInterop WebCore WebCorePrefix.h PREFIX_LANGUAGES CXX OBJCXX)
    target_compile_definitions(WebCore_SwiftInterop PRIVATE WEBCORE_COMPILING_SWIFT_INTEROP_SUBTARGET)
    if (TARGET WebCoreWebGL)
        target_include_directories(WebCore_SwiftInterop PRIVATE "${WebCoreWebGL_HEADER_DIR}" "${WebCoreWebGL_INTEROP_MODULE_DIR}")
        add_dependencies(WebCore_SwiftInterop WebCoreWebGL_SwiftInterop)
    endif ()

    if (NOT APPLE AND NOT WIN32)
        # ThreadedScrollingTree::dispatchToScrollingCoordinator takes a block, which Swift calls on every port, so this file is
        # built with blocks and WebCore links the blocks runtime; so is ResourceMonitorDispatch.cpp, for the resource monitors.
        string(JSON _blocks_runtime_dir GET "${WEBKIT_SWIFT_TARGET_INFO}" "paths" "runtimeLibraryPaths" 0)
        string(JSON _blocks_resource_dir GET "${WEBKIT_SWIFT_TARGET_INFO}" "paths" "runtimeResourcePath")
        set_source_files_properties(${WEBCORE_DIR}/page/scrolling/ThreadedScrollingTree.cpp PROPERTIES COMPILE_OPTIONS "-fblocks;-isystem${_blocks_resource_dir}/Block")
        if (ENABLE_CONTENT_EXTENSIONS)
            set_source_files_properties(${WEBCORE_DIR}/loader/ResourceMonitorDispatch.cpp PROPERTIES COMPILE_OPTIONS "-fblocks;-isystem${_blocks_resource_dir}/Block")
        endif ()
        if (USE_SWIFT_EMBEDDED)
            # FIXME: The toolchain's shared blocks runtime is not visible in the web process's sandbox, and Embedded
            # WebKit needs no Swift library at run time, so link the static one.
            string(REPLACE "/lib/swift/" "/lib/swift_static/" _blocks_runtime_dir "${_blocks_runtime_dir}")
            find_library(BLOCKS_RUNTIME_STATIC_LIBRARY NAMES libBlocksRuntime.a HINTS "${_blocks_runtime_dir}" NO_DEFAULT_PATH REQUIRED)
            target_link_libraries(WebCore PRIVATE "${BLOCKS_RUNTIME_STATIC_LIBRARY}")
        else ()
            find_library(BLOCKS_RUNTIME_LIBRARY BlocksRuntime HINTS "${_blocks_runtime_dir}" NO_DEFAULT_PATH REQUIRED)
            target_link_libraries(WebCore PRIVATE "${BLOCKS_RUNTIME_LIBRARY}")
        endif ()
    endif ()

    set(_interop_objs "$<FILTER:$<TARGET_OBJECTS:WebCore_SwiftInterop>,EXCLUDE,\\.(g|p)ch$>")
    set(_interop_rsp "${CMAKE_CURRENT_BINARY_DIR}/CMakeFiles/WebCore_SwiftInterop.dir/$<CONFIG>/objects.rsp")
    file(GENERATE OUTPUT "${_interop_rsp}" CONTENT "$<JOIN:${_interop_objs},\n>")
    if (WebCore_LIBRARY_TYPE STREQUAL "OBJECT")
        # An object library links nothing itself: the targets that link WebCore's objects link these too.
        target_sources(WebCore INTERFACE ${_interop_objs})
    else ()
        target_link_options(WebCore PRIVATE "@${_interop_rsp}")
        set_property(TARGET WebCore APPEND PROPERTY LINK_DEPENDS "${_interop_objs};${_interop_rsp}")
    endif ()
endif ()

if (USE_APPLE_INTERNAL_SDK)
    WEBKIT_TARGET_USE_PGO(WebCore PROFILE WebCore)
endif ()

# Specify dependencies explicitly so we can generate derived sources before our
# upstream targets finish linking.
set(_WebCore_generated_sources ${WebCore_SOURCES})
string(REPLACE "." "\\." _WebCore_derived_re "${WebCore_DERIVED_SOURCES_DIR}")
list(FILTER _WebCore_generated_sources INCLUDE REGEX "^${_WebCore_derived_re}/")
add_custom_target(WebCoreGeneratedSources DEPENDS
    ${_WebCore_generated_sources}
    ${WebCore_DERIVED_BUILTIN_HEADERS}
    ${WebCore_DERIVED_SOURCES_DIR}/ModernMediaControls.css
    ${WebCore_DERIVED_SOURCES_DIR}/ModernMediaControls.js
)
unset(_WebCore_generated_sources)
unset(_WebCore_derived_re)
add_dependencies(WebCoreGeneratedSources JavaScriptCoreSharedScripts WTF_CopyPreferences)
add_dependencies(WebCore WebCoreGeneratedSources)

if (DEFINED WebCore_EXTRA_LINK_OPTIONS)
    target_link_options(WebCore PRIVATE ${WebCore_EXTRA_LINK_OPTIONS})
endif ()

# CMake selects the Swift linker for targets that have Swift sources or
# transitively depend on Swift libraries (PAL). Force the CXX linker -- swiftc
# mishandles -I include paths during linking.
set_target_properties(WebCore PROPERTIES LINKER_LANGUAGE CXX)

if (APPLE)
    if (USE_LIBWEBRTC)
        target_link_options(WebCore PRIVATE
            "LINKER:-weak_library,$<TARGET_FILE:webrtc>")
        add_dependencies(WebCore webrtc)
    endif ()

    if (TARGET ANGLE-shared)
        # ANGLE arrives through the ANGLE::* interface targets, so override the
        # link feature rather than the link itself.
        set_property(TARGET WebCore PROPERTY LINK_LIBRARY_OVERRIDE_ANGLE-shared WEAK_LIBRARY)
    endif ()

    # Use target_link_options with LINKER: so CMake translates these for
    # whichever linker driver is used (clang or swiftc).
    # -sub_library names a dylib on the link line. ld64.lld matches it against
    # the file a dylib was first loaded from, and a framework's re-export loads
    # libobjc as libobjc.A.dylib, so load libobjc first, ahead of the frameworks.
    target_link_options(WebCore PRIVATE
        "LINKER:-lobjc"
        "LINKER:-sub_library,libobjc"
        "LINKER:-umbrella,WebKit"
        "LINKER:-weak-lxslt"
        "LINKER:-allowable_client,WebCoreTestSupport"
        "LINKER:-allowable_client,WebKit2"
        "LINKER:-allowable_client,WebKitLegacy"
        "LINKER:-allowable_client,WebKitTestRunner"
        "LINKER:-allowable_client,WebKitTestRunnerApp"
        "LINKER:-allowable_client,WebKitTestRunnerInjectedBundle"
        "LINKER:-allowable_client,DumpRenderTree"
        "LINKER:-allowable_client,InjectedBundleTestWebKitAPI"
        "LINKER:-allowable_client,TestIPC"
        "LINKER:-allowable_client,TestWebCore"
        "LINKER:-allowable_client,TestWebKitAPI"
        "LINKER:-allowable_client,TestWebKitAPIPlugIn"
        "LINKER:-allowable_client,TestWebKitLegacy"
    )
endif ()

# The -ftree-sra optimization (implicit with -O2) causes crashes when
# allocating large chunks of memory using bmalloc on Intel 32bit.
# See https://bugs.webkit.org/show_bug.cgi?id=146440
string(TOLOWER ${CMAKE_HOST_SYSTEM_PROCESSOR} LOWERCASE_CMAKE_HOST_SYSTEM_PROCESSOR)
if (CMAKE_COMPILER_IS_GNUCXX AND "${LOWERCASE_CMAKE_HOST_SYSTEM_PROCESSOR}" MATCHES "(i[3-6]86|x86)$")
    WEBKIT_ADD_TARGET_CXX_FLAGS(WebCore -fno-tree-sra)
endif ()
# These files are very large and exhaust virtual memory on 32-bit ARM.
if (WTF_CPU_ARM AND NOT CMAKE_CROSSCOMPILING)
    set(DerivedSources_COMPILE_OPTIONS -O0 -DRELEASE_WITHOUT_OPTIMIZATIONS=ON)
    set_source_files_properties(${WebCore_DERIVED_SOURCES_DIR}/JSDOMWindow.cpp ${WebCore_DERIVED_SOURCES_DIR}/JSDOMWindowConstructorAttributes.cpp PROPERTIES
        COMPILE_OPTIONS "${DerivedSources_COMPILE_OPTIONS}"
        SKIP_PRECOMPILE_HEADERS ON)
endif ()

if (ENABLE_WEBCORE_TEST_SUPPORT)
    WEBKIT_ADD_PREFIX_HEADER(WebCoreTestSupport WebCorePrefix.h PREFIX_NO_CODEGEN PREFIX_LANGUAGES CXX OBJCXX)

    WEBKIT_COPY_FILES(Copy_WebCoreTestSupportPrivateHeaders
        DESTINATION ${WebCore_PRIVATE_FRAMEWORK_HEADERS_DIR}/WebCoreTestSupport
        FILES ${WebCoreTestSupport_PRIVATE_HEADERS}
        FLATTENED
    )
    if (NOT USE_HEADER_MAPS)
        list(APPEND WebCoreTestSupport_INTERFACE_DEPENDENCIES Copy_WebCoreTestSupportPrivateHeaders)
    endif ()

    list(APPEND WebCoreTestSupport_INCLUDE_DIRECTORIES ${WebCore_INCLUDE_DIRECTORIES})
    list(APPEND WebCoreTestSupport_PRIVATE_INCLUDE_DIRECTORIES ${WebCore_PRIVATE_INCLUDE_DIRECTORIES})
    list(APPEND WebCoreTestSupport_SYSTEM_INCLUDE_DIRECTORIES ${WebCore_SYSTEM_INCLUDE_DIRECTORIES})

    WEBKIT_LIBRARY(WebCoreTestSupport)
    set_target_properties(WebCoreTestSupport PROPERTIES LINKER_LANGUAGE CXX)

    if (APPLE AND USE_LIBWEBRTC)
        # testing/MockLibWebRTCPeerConnection.cpp subclasses webrtc interfaces, so
        # this library and TestWebCore (SharedVideoFrame.mm) resolve those symbols from libwebrtc.dylib.
        target_link_options(WebCoreTestSupport PUBLIC
            "LINKER:-weak_library,$<TARGET_FILE:webrtc>")
        add_dependencies(WebCoreTestSupport webrtc)
    endif ()
endif ()

if (${WebCore_LIBRARY_TYPE} MATCHES "SHARED")
    # Unquoted empty PROJECT_VERSION_MAJOR makes CMake parse SOVERSION as VERSION's value
    # -> Versions/SOVERSION/ instead of Versions/A/. Mac builds set FRAMEWORK_VERSION directly.
    if (APPLE)
        set_target_properties(WebCore PROPERTIES FRAMEWORK_VERSION A)
    elseif (PROJECT_VERSION)
        set_target_properties(WebCore PROPERTIES VERSION ${PROJECT_VERSION} SOVERSION ${PROJECT_VERSION_MAJOR})
    endif ()
    install(TARGETS WebCore DESTINATION "${LIB_INSTALL_DIR}")
endif ()

# Each framework that WebCore soft-links and that its Swift imports needs both of its autolink flags
# (WebCore_SOFT_LINKED_SWIFT_FRAMEWORKS above), or the import loads it with WebCore.
if (DEFINED WebCore_SOFT_LINKED_SWIFT_FRAMEWORKS)
    set(_webcore_swift_imports ${WebCore_SOFT_LINK_ACCESSOR_FRAMEWORKS})
    get_target_property(_webcore_sources WebCore SOURCES)
    foreach (_source IN LISTS _webcore_sources)
        if (_source MATCHES "\\.swift$" AND EXISTS "${_source}")
            file(STRINGS "${_source}" _import_lines REGEX "^[ \t]*(@[A-Za-z_]+ +)*((public|package|internal|fileprivate|private) +)?import +[A-Za-z]+")
            foreach (_line IN LISTS _import_lines)
                string(REGEX REPLACE "^[ \t]*(@[A-Za-z_]+ +)*((public|package|internal|fileprivate|private) +)?import +([A-Za-z]+).*$" "\\4" _module "${_line}")
                list(APPEND _webcore_swift_imports ${_module})
            endforeach ()
        endif ()
    endforeach ()
    foreach (_framework IN ITEMS AVFAudio AVFoundation AVKit AudioToolbox AudioToolboxCore CoreML CoreMedia MediaToolbox ScreenCaptureKit Vision VideoToolbox)
        if (_framework IN_LIST _webcore_swift_imports AND NOT _framework IN_LIST WebCore_SOFT_LINKED_SWIFT_FRAMEWORKS)
            message(FATAL_ERROR "WebCore's Swift imports ${_framework}, which WebCore soft-links: add it to WebCore_SOFT_LINKED_SWIFT_FRAMEWORKS, and to WK_SOFT_LINKED_FRAMEWORKS_SWIFT_FLAGS in WebCore.xcconfig")
        endif ()
    endforeach ()
endif ()
