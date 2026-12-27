/* SPDX-License-Identifier: GPL-3.0-or-later */
/*
 * OS-independent C17 WBDI payload builders & validators.
 */
#include "fp_wbdi_codec.h"
#include <string.h>

static size_t wbdi_align8(size_t v) {
    return (v + 7u) & ~(size_t)7u;
}

static void wbdi_copy_ascii_to_utf16(uint16_t *dst, size_t dst_chars, const char *src) {
    if (!dst || dst_chars == 0u) return;
    memset(dst, 0, dst_chars * sizeof(uint16_t));
    if (!src) return;
    for (size_t i = 0; i + 1u < dst_chars && src[i] != '\0'; i++) {
        dst[i] = (uint16_t)(uint8_t)src[i];
    }
}

int FpWbdiPackOutput(
    void *out_buf,
    size_t out_cap,
    const void *payload,
    size_t needed_size,
    size_t *bytes_written)
{
    if (!bytes_written) return FP_WBDI_ERR_INVALID;
    *bytes_written = 0u;
    if (!out_buf || !payload || needed_size < sizeof(uint32_t) || needed_size > 0x7FFFFFFFu) {
        return FP_WBDI_ERR_INVALID;
    }
    if (out_cap < sizeof(uint32_t)) {
        return FP_WBDI_ERR_BUFFER_TOO_SMALL;
    }
    if (out_cap < needed_size) {
        uint32_t need32 = (uint32_t)needed_size;
        memcpy(out_buf, &need32, sizeof(need32));
        *bytes_written = sizeof(uint32_t);
        return FP_WBDI_PROBE_SIZE;
    }
    memcpy(out_buf, payload, needed_size);
    *bytes_written = needed_size;
    return FP_WBDI_OK;
}

void FpWbdiBuildAttributes(
    FP_WBDI_SENSOR_ATTRIBUTES *out,
    const char *serial_ascii,
    uint32_t fw_major,
    uint32_t fw_minor,
    uint32_t capabilities)
{
    if (!out) return;
    memset(out, 0, sizeof(*out));
    out->PayloadSize = (uint32_t)sizeof(*out);
    out->WinBioHresult = FP_WINBIO_S_OK;
    out->WinBioVersion.MajorVersion = FP_WBDI_MAJOR_VERSION;
    out->WinBioVersion.MinorVersion = FP_WBDI_MINOR_VERSION;
    out->SensorType = FP_WINBIO_TYPE_FINGERPRINT;
    out->SensorSubType = FP_WINBIO_SUBTYPE_TOUCH;
    out->Capabilities = capabilities ? capabilities : FP_WINBIO_CAPABILITY_SENSOR;
    wbdi_copy_ascii_to_utf16(out->ManufacturerName, 256u, "Qualcomm/Xiaomi");
    wbdi_copy_ascii_to_utf16(out->ModelName, 256u, "QFS4008");
    wbdi_copy_ascii_to_utf16(out->SerialNumber, 256u,
                             (serial_ascii && serial_ascii[0]) ? serial_ascii : "1420301000002A4BD0B497");
    out->FirmwareVersion.MajorVersion = fw_major;
    out->FirmwareVersion.MinorVersion = fw_minor;
    out->SupportedFormatEntries = 1u;
    out->SupportedFormat[0].Owner = FP_WINBIO_ANSI_381_OWNER;
    out->SupportedFormat[0].Type = FP_WINBIO_ANSI_381_TYPE;
}

void FpWbdiBuildBlank(FP_WBDI_BLANK_PAYLOAD *out, int32_t hresult) {
    if (!out) return;
    memset(out, 0, sizeof(*out));
    out->PayloadSize = (uint32_t)sizeof(*out);
    out->WinBioHresult = hresult;
}

void FpWbdiBuildCalibration(FP_WBDI_CALIBRATION_INFO *out, int32_t hresult) {
    if (!out) return;
    memset(out, 0, sizeof(*out));
    out->PayloadSize = (uint32_t)sizeof(*out);
    out->WinBioHresult = hresult;
    out->CalibrationData.Size = 0u;
}

void FpWbdiBuildDiagnostics(FP_WBDI_DIAGNOSTICS *out, int32_t hresult, uint32_t sensor_status) {
    if (!out) return;
    memset(out, 0, sizeof(*out));
    out->PayloadSize = (uint32_t)sizeof(*out);
    out->WinBioHresult = hresult;
    out->SensorStatus = sensor_status;
    out->VendorDiagnostics.Size = 0u;
}

int FpWbdiValidateCaptureParams(
    const void *in_buf,
    size_t in_len,
    int32_t *hresult_out)
{
    if (!hresult_out) return FP_WBDI_ERR_INVALID;
    *hresult_out = FP_WINBIO_S_OK;
    if (!in_buf || in_len != sizeof(FP_WBDI_CAPTURE_PARAMETERS)) {
        return FP_WBDI_ERR_BAD_PARAMS;
    }

    FP_WBDI_CAPTURE_PARAMETERS p;
    memcpy(&p, in_buf, sizeof(p));
    if (p.PayloadSize != sizeof(FP_WBDI_CAPTURE_PARAMETERS)) {
        return FP_WBDI_ERR_BAD_PARAMS;
    }

    if ((p.Purpose & (FP_WINBIO_PURPOSE_VERIFY |
                      FP_WINBIO_PURPOSE_IDENTIFY |
                      FP_WINBIO_PURPOSE_ENROLL |
                      FP_WINBIO_PURPOSE_ENROLL_VERIFY |
                      FP_WINBIO_PURPOSE_ENROLL_IDENTIFY |
                      FP_WINBIO_PURPOSE_AUDIT)) == 0u) {
        *hresult_out = FP_WINBIO_E_UNSUPPORTED_PURPOSE;
        return FP_WBDI_ERR_BAD_PARAMS;
    }

    if ((p.Flags & (FP_WINBIO_DATA_FLAG_RAW |
                    FP_WINBIO_DATA_FLAG_INTERMEDIATE |
                    FP_WINBIO_DATA_FLAG_PROCESSED)) == 0u) {
        *hresult_out = FP_WINBIO_E_UNSUPPORTED_DATA_TYPE;
        return FP_WBDI_ERR_BAD_PARAMS;
    }

    /* Accept ANSI 381 (0x001B/0x0401) or unspecified (0/0) or vendor owner (0xFFFF) */
    if (!((p.Format.Owner == 0u && p.Format.Type == 0u) ||
          (p.Format.Owner == FP_WINBIO_ANSI_381_OWNER && p.Format.Type == FP_WINBIO_ANSI_381_TYPE) ||
          (p.Format.Owner == FP_WINBIO_VENDOR_OWNER))) {
        *hresult_out = FP_WINBIO_E_UNSUPPORTED_DATA_FORMAT;
        return FP_WBDI_ERR_BAD_PARAMS;
    }

    return FP_WBDI_OK;
}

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
    size_t *total_bytes_out)
{
    if (!total_bytes_out) return FP_WBDI_ERR_INVALID;
    if (vendor_len > 0u && !vendor_data) return FP_WBDI_ERR_INVALID;
    if (vendor_len > 1024u * 1024u) return FP_WBDI_ERR_OVERFLOW;

    size_t cap_data_off = offsetof(FP_WBDI_CAPTURE_DATA, CaptureData) + offsetof(FP_WBDI_DATA, Data);
    size_t bir_hdr_off = sizeof(FP_WBDI_BIR);
    size_t vdb_off = bir_hdr_off + sizeof(FP_WBDI_BIR_HEADER); /* 32 + 48 = 80 (8-byte aligned) */
    size_t bir_size = (vendor_len > 0u) ? (vdb_off + wbdi_align8(vendor_len)) : vdb_off;
    size_t total = cap_data_off + bir_size;
    *total_bytes_out = total;

    if (!out_buf) {
        return (out_cap == 0u) ? FP_WBDI_OK : FP_WBDI_ERR_INVALID;
    }
    if (out_cap < total) {
        return FP_WBDI_ERR_BUFFER_TOO_SMALL;
    }

    memset(out_buf, 0, total);
    FP_WBDI_CAPTURE_DATA cd;
    memset(&cd, 0, sizeof(cd));
    cd.PayloadSize = (uint32_t)total;
    cd.WinBioHresult = hresult;
    cd.SensorStatus = sensor_status;
    cd.RejectDetail = reject_detail;
    cd.CaptureData.Size = (uint32_t)bir_size;
    memcpy(out_buf, &cd, cap_data_off);

    uint8_t *bir_base = out_buf + cap_data_off;
    FP_WBDI_BIR bir;
    memset(&bir, 0, sizeof(bir));
    bir.HeaderBlock.Offset = (uint32_t)bir_hdr_off;
    bir.HeaderBlock.Size = (uint32_t)sizeof(FP_WBDI_BIR_HEADER);
    if (vendor_len > 0u) {
        bir.VendorDataBlock.Offset = (uint32_t)vdb_off;
        bir.VendorDataBlock.Size = (uint32_t)vendor_len;
        memcpy(bir_base + vdb_off, vendor_data, vendor_len);
    }
    memcpy(bir_base, &bir, sizeof(bir));

    FP_WBDI_BIR_HEADER hdr;
    memset(&hdr, 0, sizeof(hdr));
    hdr.ValidFields = (uint16_t)(FP_WINBIO_BIR_FIELD_BIOMETRIC_TYPE |
                                 FP_WINBIO_BIR_FIELD_CBEFF_HDR_VER |
                                 FP_WINBIO_BIR_FIELD_PATRON_HDR_VER |
                                 FP_WINBIO_BIR_FIELD_BIOMETRIC_PURPOSE |
                                 FP_WINBIO_BIR_FIELD_QUALITY |
                                 FP_WINBIO_BIR_FIELD_PRODUCT_ID);
    hdr.HeaderVersion = FP_WINBIO_CBEFF_VER;
    hdr.PatronHeaderVersion = FP_WINBIO_PATRON_VER;
    hdr.DataFlags = (uint8_t)((data_flags ? data_flags : FP_WINBIO_DATA_FLAG_PROCESSED) |
                              FP_WINBIO_DATA_FLAG_OPTION_MASK_PRESENT);
    hdr.Type = FP_WINBIO_TYPE_FINGERPRINT;
    hdr.Subtype = 0u;
    hdr.Purpose = purpose ? purpose : FP_WINBIO_PURPOSE_IDENTIFY;
    hdr.DataQuality = quality;
    hdr.ProductId.Owner = FP_WINBIO_VENDOR_OWNER;
    hdr.ProductId.Type = FP_WINBIO_VENDOR_TYPE_QFS4008;
    memcpy(bir_base + bir_hdr_off, &hdr, sizeof(hdr));
    return FP_WBDI_OK;
}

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
    size_t *total_bytes_out)
{
    if (!total_bytes_out) return FP_WBDI_ERR_INVALID;
    if (pixel_len > 0u && !pixels) return FP_WBDI_ERR_INVALID;
    if (width == 0u || height == 0u) return FP_WBDI_ERR_BAD_PARAMS;
    size_t expected_pixels = (size_t)width * (size_t)height;
    if (pixel_len < expected_pixels || pixel_len > 1024u * 1024u) {
        return FP_WBDI_ERR_OVERFLOW;
    }

    size_t cap_data_off = offsetof(FP_WBDI_CAPTURE_DATA, CaptureData) + offsetof(FP_WBDI_DATA, Data);
    size_t bir_hdr_off = sizeof(FP_WBDI_BIR);
    size_t sdb_off = bir_hdr_off + sizeof(FP_WBDI_BIR_HEADER); /* 80 */
    size_t rec_off = sizeof(FP_WBDI_BDB_ANSI_381_HEADER); /* 40 */
    size_t img_off = rec_off + sizeof(FP_WBDI_BDB_ANSI_381_RECORD); /* 56 */
    size_t sdb_len = img_off + expected_pixels;
    size_t bir_size = sdb_off + wbdi_align8(sdb_len);
    size_t total = cap_data_off + bir_size;
    *total_bytes_out = total;

    if (!out_buf) {
        return (out_cap == 0u) ? FP_WBDI_OK : FP_WBDI_ERR_INVALID;
    }
    if (out_cap < total) {
        return FP_WBDI_ERR_BUFFER_TOO_SMALL;
    }

    memset(out_buf, 0, total);
    FP_WBDI_CAPTURE_DATA cd;
    memset(&cd, 0, sizeof(cd));
    cd.PayloadSize = (uint32_t)total;
    cd.WinBioHresult = hresult;
    cd.SensorStatus = sensor_status;
    cd.RejectDetail = reject_detail;
    cd.CaptureData.Size = (uint32_t)bir_size;
    memcpy(out_buf, &cd, cap_data_off);

    uint8_t *bir_base = out_buf + cap_data_off;
    FP_WBDI_BIR bir;
    memset(&bir, 0, sizeof(bir));
    bir.HeaderBlock.Offset = (uint32_t)bir_hdr_off;
    bir.HeaderBlock.Size = (uint32_t)sizeof(FP_WBDI_BIR_HEADER);
    bir.StandardDataBlock.Offset = (uint32_t)sdb_off;
    bir.StandardDataBlock.Size = (uint32_t)sdb_len;
    memcpy(bir_base, &bir, sizeof(bir));

    FP_WBDI_BIR_HEADER hdr;
    memset(&hdr, 0, sizeof(hdr));
    hdr.ValidFields = (uint16_t)(FP_WINBIO_BIR_FIELD_BIOMETRIC_TYPE |
                                 FP_WINBIO_BIR_FIELD_CBEFF_HDR_VER |
                                 FP_WINBIO_BIR_FIELD_PATRON_HDR_VER |
                                 FP_WINBIO_BIR_FIELD_BIOMETRIC_PURPOSE |
                                 FP_WINBIO_BIR_FIELD_QUALITY |
                                 FP_WINBIO_BIR_FIELD_PRODUCT_ID);
    hdr.HeaderVersion = FP_WINBIO_CBEFF_VER;
    hdr.PatronHeaderVersion = FP_WINBIO_PATRON_VER;
    hdr.DataFlags = (uint8_t)((data_flags ? data_flags : FP_WINBIO_DATA_FLAG_RAW) |
                              FP_WINBIO_DATA_FLAG_OPTION_MASK_PRESENT);
    hdr.Type = FP_WINBIO_TYPE_FINGERPRINT;
    hdr.Purpose = purpose ? purpose : FP_WINBIO_PURPOSE_IDENTIFY;
    hdr.DataQuality = quality;
    hdr.BiometricDataFormat.Owner = FP_WINBIO_ANSI_381_OWNER;
    hdr.BiometricDataFormat.Type = FP_WINBIO_ANSI_381_TYPE;
    hdr.ProductId.Owner = FP_WINBIO_VENDOR_OWNER;
    hdr.ProductId.Type = FP_WINBIO_VENDOR_TYPE_QFS4008;
    memcpy(bir_base + bir_hdr_off, &hdr, sizeof(hdr));

    uint8_t *sdb = bir_base + sdb_off;
    FP_WBDI_BDB_ANSI_381_HEADER ah;
    memset(&ah, 0, sizeof(ah));
    ah.RecordLength = (uint64_t)sdb_len;
    ah.FormatIdentifier = 0x46495200u; /* 'FIR\0' */
    ah.VersionNumber = 0x30313000u;    /* '010\0' */
    ah.ProductId.Owner = FP_WINBIO_VENDOR_OWNER;
    ah.ProductId.Type = FP_WINBIO_VENDOR_TYPE_QFS4008;
    ah.ImageAcquisitionLevel = 31u;
    ah.HorizontalScanResolution = dpi;
    ah.VerticalScanResolution = dpi;
    ah.HorizontalImageResolution = dpi;
    ah.VerticalImageResolution = dpi;
    ah.ElementCount = 1u;
    ah.ScaleUnits = 1u; /* pixels per inch */
    ah.PixelDepth = 8u;
    ah.ImageCompressionAlg = 0u; /* uncompressed */
    memcpy(sdb, &ah, sizeof(ah));

    FP_WBDI_BDB_ANSI_381_RECORD rec;
    memset(&rec, 0, sizeof(rec));
    rec.BlockLength = (uint32_t)(sizeof(FP_WBDI_BDB_ANSI_381_RECORD) + expected_pixels);
    rec.HorizontalLineLength = width;
    rec.VerticalLineLength = height;
    rec.Position = 0u;
    rec.CountOfViews = 1u;
    rec.ViewNumber = 1u;
    rec.ImageQuality = (quality >= 0) ? (uint8_t)quality : 0xFEu;
    rec.ImpressionType = 0u; /* live-scan plain */
    memcpy(sdb + rec_off, &rec, sizeof(rec));

    memcpy(sdb + img_off, pixels, expected_pixels);
    return FP_WBDI_OK;
}
