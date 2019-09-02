# Build libcamera_client.so
lib_LTLIBRARIES = libcamera1_client.la

# enable Metadata and camera client.
libcamera1_client_la_SOURCES := Camera.cpp
libcamera1_client_la_SOURCES += CameraMetadata.cpp
libcamera1_client_la_SOURCES += CameraParameters.cpp
libcamera1_client_la_SOURCES += CaptureResult.cpp
libcamera1_client_la_SOURCES += CameraParameters2.cpp
libcamera1_client_la_SOURCES += ICamera.cpp
libcamera1_client_la_SOURCES += ICameraClient.cpp
libcamera1_client_la_SOURCES += ICameraService.cpp
libcamera1_client_la_SOURCES += ICameraServiceListener.cpp
libcamera1_client_la_SOURCES += ICameraServiceProxy.cpp
libcamera1_client_la_SOURCES += ICameraRecordingProxy.cpp
libcamera1_client_la_SOURCES += ICameraRecordingProxyListener.cpp
libcamera1_client_la_SOURCES += camera2/ICameraDeviceUser.cpp
libcamera1_client_la_SOURCES += camera2/ICameraDeviceCallbacks.cpp
libcamera1_client_la_SOURCES += camera2/CaptureRequest.cpp
libcamera1_client_la_SOURCES += camera2/OutputConfiguration.cpp
libcamera1_client_la_SOURCES += CameraBase.cpp
libcamera1_client_la_SOURCES += CameraUtils.cpp
libcamera1_client_la_SOURCES += VendorTagDescriptor.cpp
libcamera1_client_la_SOURCES += $(top_srcdir)/services/utils/CameraTraces.cpp

libcamera1_client_la_CPPFLAGS := -I$(top_srcdir)/include -I$(top_srcdir)/services/
libcamera1_client_la_CPPFLAGS += -std=c++11 -O0 -g -rdynamic -funwind-tables
libcamera1_client_la_LDFLAGS  := -lcutils -lutils -llog -lbinder -lhardware -lui -lcamera_metadata
