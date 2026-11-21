// Candidate SSDT only; not included in the default firmware build.
// Reserve the actual dada SMEM region for the read-only diagnostic driver.
DefinitionBlock ("", "SSDT", 2, "DADA", "SMEMDIAG", 0x00000001)
{
    Scope (\_SB)
    {
        Device (DUSB)
        {
            Name (_HID, "DAD0001")
            Name (_UID, Zero)
            Name (_STA, 0x0F)
            Name (_CRS, ResourceTemplate ()
            {
                Memory32Fixed (ReadOnly, 0x81D00000, 0x00200000)
            })
        }
    }
}
