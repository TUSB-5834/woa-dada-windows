/* SPDX-License-Identifier: GPL-3.0-or-later */
/*
 * OS-independent C17 WBDI payload builders & validators matching Windows 11
 * ARM64 10.0.26100.0 winbio_ioctl.h / winbio_types.h / winbio_err.h.
 */
#ifndef DADA_FP_WBDI_CODEC_H
#define DADA_FP_WBDI_CODEC_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define FP_WBDI_OK                      0
#define FP_WBDI_PROBE_SIZE              1
#define FP_WBDI_ERR_INVALID             -1
#define FP_WBDI_ERR_BUFFER_TOO_SMALL    -2
#define FP_WBDI_ERR_OVERFLOW            -3
#define FP_WBDI_ERR_BAD_PARAMS          -4

#define FP_WBDI_MAJOR_VERSION           1u
#define FP_WBDI_MINOR_VERSION           0u

#define FP_WINBIO_TYPE_FINGERPRINT      0x00000008u
#define FP_WINBIO_SUBTYPE_TOUCH         0x00000002u
#define FP_WINBIO_CAPABILITY_SENSOR     0x00000001u

#define FP_WINBIO_SENSOR_STATUS_UNKNOWN 0u
#define FP_WINBIO_SENSOR_ACCEPT         1u
#define FP_WINBIO_SENSOR_REJECT         2u
#define FP_WINBIO_SENSOR_READY          3u
#define FP_WINBIO_SENSOR_BUSY           4u
#define FP_WINBIO_SENSOR_NOT_CALIBRATED 5u
#define FP_WINBIO_SENSOR_FAILURE        6u

#define FP_WINBIO_ANSI_381_OWNER        0x001Bu
#define FP_WINBIO_ANSI_381_TYPE         0x0401u

#define FP_WINBIO_VENDOR_OWNER          0xFFFFu
#define FP_WINBIO_VENDOR_TYPE_QFS4008   0x0001u

#define FP_WINBIO_BIR_ALIGN             8u
#define FP_WINBIO_CBEFF_VER             0x11u
#define FP_WINBIO_PATRON_VER            0x11u

#define FP_WINBIO_BIR_FIELD_BIOMETRIC_TYPE      0x0040u
#define FP_WINBIO_BIR_FIELD_BIOMETRIC_SUBTYPE   0x0080u
#define FP_WINBIO_BIR_FIELD_CBEFF_HDR_VER       0x0100u
#define FP_WINBIO_BIR_FIELD_PATRON_HDR_VER      0x0200u
#define FP_WINBIO_BIR_FIELD_BIOMETRIC_PURPOSE   0x0400u
#define FP_WINBIO_BIR_FIELD_QUALITY             0x1000u
#define FP_WINBIO_BIR_FIELD_PRODUCT_ID          0x0002u

#define FP_WINBIO_DATA_FLAG_RAW                 0x20u
#define FP_WINBIO_DATA_FLAG_INTERMEDIATE        0x40u
#define FP_WINBIO_DATA_FLAG_PROCESSED           0x80u
#define FP_WINBIO_DATA_FLAG_OPTION_MASK_PRESENT 0x08u

#define FP_WINBIO_PURPOSE_VERIFY                0x01u
#define FP_WINBIO_PURPOSE_IDENTIFY              0x02u
#define FP_WINBIO_PURPOSE_ENROLL                0x04u
#define FP_WINBIO_PURPOSE_ENROLL_VERIFY         0x08u
#define FP_WINBIO_PURPOSE_ENROLL_IDENTIFY       0x10u
#define FP_WINBIO_PURPOSE_AUDIT                 0x80u

#define FP_WINBIO_S_OK                          ((int32_t)0x00000000L)
#define FP_WINBIO_E_CANCELED                    ((int32_t)0x80098004L)
#define FP_WINBIO_E_CAPTURE_ABORTED             ((int32_t)0x80098006L)
#define FP_WINBIO_E_BAD_CAPTURE                 ((int32_t)0x80098008L)
#define FP_WINBIO_E_DATA_COLLECTION_IN_PROGRESS ((int32_t)0x8009800BL)
#define FP_WINBIO_E_UNSUPPORTED_DATA_FORMAT     ((int32_t)0x8009800CL)
#define FP_WINBIO_E_UNSUPPORTED_DATA_TYPE       ((int32_t)0x8009800DL)
#define FP_WINBIO_E_UNSUPPORTED_PURPOSE         ((int32_t)0x8009800EL)
#define FP_WINBIO_E_INVALID_DEVICE_STATE        ((int32_t)0x8009800FL)
#define FP_WINBIO_E_DEVICE_BUSY                 ((int32_t)0x80098010L)
#define FP_WINBIO_E_SENSOR_UNAVAILABLE          ((int32_t)0x80098034L)

typedef struct {
    uint32_t MajorVersion;
    uint32_t MinorVersion;
} FP_WBDI_VERSION;

typedef struct {
    uint16_t Owner;
    uint16_t Type;
} FP_WBDI_REGISTERED_FORMAT;

typedef struct {
    uint32_t PayloadSize;
    int32_t  WinBioHresult;
    FP_WBDI_VERSION WinBioVersion;
    uint32_t SensorType;
    uint32_t SensorSubType;
    uint32_t Capabilities;
    uint16_t ManufacturerName[256];
    uint16_t ModelName[256];
    uint16_t SerialNumber[256];
    FP_WBDI_VERSION FirmwareVersion;
    uint32_t SupportedFormatEntries;
    FP_WBDI_REGISTERED_FORMAT SupportedFormat[1];
} FP_WBDI_SENSOR_ATTRIBUTES;

typedef struct {
    uint32_t Size;
    uint8_t  Data[1];
} FP_WBDI_DATA;

typedef struct {
    uint32_t PayloadSize;
    int32_t  WinBioHresult;
} FP_WBDI_BLANK_PAYLOAD;

typedef struct {
    uint32_t PayloadSize;
    int32_t  WinBioHresult;
    FP_WBDI_DATA CalibrationData;
} FP_WBDI_CALIBRATION_INFO;

typedef struct {
    uint32_t PayloadSize;
    int32_t  WinBioHresult;
    uint32_t SensorStatus;
    FP_WBDI_DATA VendorDiagnostics;
} FP_WBDI_DIAGNOSTICS;

typedef struct {
    uint32_t PayloadSize;
    uint8_t  Purpose;
    uint8_t  Reserved0;
    FP_WBDI_REGISTERED_FORMAT Format;
    uint8_t  Reserved1[2];
    uint8_t  VendorFormat[16];
    uint8_t  Flags;
    uint8_t  Reserved2[3];
} FP_WBDI_CAPTURE_PARAMETERS;

typedef struct {
    uint32_t PayloadSize;
    int32_t  WinBioHresult;
    uint32_t SensorStatus;
    uint32_t RejectDetail;
    FP_WBDI_DATA CaptureData;
} FP_WBDI_CAPTURE_DATA;

typedef struct {
    uint32_t Size;
    uint32_t Offset;
} FP_WBDI_BIR_DATA;

typedef struct {
    FP_WBDI_BIR_DATA HeaderBlock;
    FP_WBDI_BIR_DATA StandardDataBlock;
    FP_WBDI_BIR_DATA VendorDataBlock;
    FP_WBDI_BIR_DATA SignatureBlock;
} FP_WBDI_BIR;

typedef struct {
    uint16_t ValidFields;
    uint8_t  HeaderVersion;
    uint8_t  PatronHeaderVersion;
    uint8_t  DataFlags;
    uint8_t  Reserved0[3];
    uint32_t Type;
    uint8_t  Subtype;
    uint8_t  Purpose;
    int8_t   DataQuality;
    uint8_t  Reserved1;
    int64_t  CreationDate;
    int64_t  BeginDate;
    int64_t  EndDate;
    FP_WBDI_REGISTERED_FORMAT BiometricDataFormat;
    FP_WBDI_REGISTERED_FORMAT ProductId;
} FP_WBDI_BIR_HEADER;

typedef struct {
    uint64_t RecordLength;
    uint32_t FormatIdentifier;
    uint32_t VersionNumber;
    FP_WBDI_REGISTERED_FORMAT ProductId;
    uint16_t CaptureDeviceId;
    uint16_t ImageAcquisitionLevel;
    uint16_t HorizontalScanResolution;
    uint16_t VerticalScanResolution;
    uint16_t HorizontalImageResolution;
    uint16_t VerticalImageResolution;
    uint8_t  ElementCount;
    uint8_t  ScaleUnits;
    uint8_t  PixelDepth;
    uint8_t  ImageCompressionAlg;
    uint16_t Reserved;
} FP_WBDI_BDB_ANSI_381_HEADER;

typedef struct {
    uint32_t BlockLength;
    uint16_t HorizontalLineLength;
    uint16_t VerticalLineLength;
    uint8_t  Position;
    uint8_t  CountOfViews;
    uint8_t  ViewNumber;
    uint8_t  ImageQuality;
    uint8_t  ImpressionType;
    uint8_t  Reserved;
} FP_WBDI_BDB_ANSI_381_RECORD;

_Static_assert(sizeof(FP_WBDI_VERSION) == 8u, "WINBIO_VERSION size");
_Static_assert(sizeof(FP_WBDI_REGISTERED_FORMAT) == 4u, "WINBIO_REGISTERED_FORMAT size");
_Static_assert(sizeof(FP_WBDI_SENSOR_ATTRIBUTES) == 1580u, "WINBIO_SENSOR_ATTRIBUTES size");
_Static_assert(sizeof(FP_WBDI_DATA) == 8u, "WINBIO_DATA size");
_Static_assert(sizeof(FP_WBDI_BLANK_PAYLOAD) == 8u, "WINBIO_BLANK_PAYLOAD size");
_Static_assert(sizeof(FP_WBDI_CALIBRATION_INFO) == 16u, "WINBIO_CALIBRATION_INFO size");
_Static_assert(sizeof(FP_WBDI_DIAGNOSTICS) == 20u, "WINBIO_DIAGNOSTICS size");
_Static_assert(sizeof(FP_WBDI_CAPTURE_PARAMETERS) == 32u, "WINBIO_CAPTURE_PARAMETERS size");
_Static_assert(sizeof(FP_WBDI_CAPTURE_DATA) == 24u, "WINBIO_CAPTURE_DATA size");
_Static_assert(sizeof(FP_WBDI_BIR) == 32u, "WINBIO_BIR size");
_Static_assert(sizeof(FP_WBDI_BIR_HEADER) == 48u, "WINBIO_BIR_HEADER size");
_Static_assert(sizeof(FP_WBDI_BDB_ANSI_381_HEADER) == 40u, "WINBIO_BDB_ANSI_381_HEADER size");
_Static_assert(sizeof(FP_WBDI_BDB_ANSI_381_RECORD) == 16u, "WINBIO_BDB_ANSI_381_RECORD size");

int FpWbdiPackOutput(
    void *out_buf,
    size_t out_cap,
    const void *payload,
    size_t needed_size,
    size_t *bytes_written);

void FpWbdiBuildAttributes(
    FP_WBDI_SENSOR_ATTRIBUTES *out,
    const char *serial_ascii,
    uint32_t fw_major,
    uint32_t fw_minor,
    uint32_t capabilities);

void FpWbdiBuildBlank(FP_WBDI_BLANK_PAYLOAD *out, int32_t hresult);
void FpWbdiBuildCalibration(FP_WBDI_CALIBRATION_INFO *out, int32_t hresult);
void FpWbdiBuildDiagnostics(FP_WBDI_DIAGNOSTICS *out, int32_t hresult, uint32_t sensor_status);

int FpWbdiValidateCaptureParams(
    const void *in_buf,
    size_t in_len,
    int32_t *hresult_out);

int FpWbdiBuildCaptureVendorBir(
    uint8_t *out_buf,
    size_t out_cap,
    int32_t hresult,
    uint32_t sensor_status,
    uint32_t reject_detail,
    uint8_t purpose,
    uint8_t data_flags,
    int8_t quality,
    const uint8_t *vendor_data,
    size_t vendor_len,
    size_t *total_bytes_out);

int FpWbdiBuildCaptureAnsi381Bir(
    uint8_t *out_buf,
    size_t out_cap,
    int32_t hresult,
    uint32_t sensor_status,
    uint32_t reject_detail,
    uint8_t purpose,
    uint8_t data_flags,
    int8_t quality,
    uint16_t width,
    uint16_t height,
    uint16_t dpi,
    const uint8_t *pixels,
    size_t pixel_len,
    size_t *total_bytes_out);

#ifdef __cplusplus
}
#endif

#endif /* DADA_FP_WBDI_CODEC_H */
