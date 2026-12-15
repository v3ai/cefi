/* ce_secz.h - a file packed sector by sector (universal C): each 512-byte sector of the file is
 * its own compressed piece, so any sector can be read at any time, in one call, without RAM.
 * The USB drive serves the TunerStudio .ini (about 450 KB) out of flash with it (ce_rdisk).
 *
 * A piece is one RFC 1951 (deflate) final block with the fixed Huffman codes. Its matches
 * reach back into the sector itself and into a dictionary of the file's most repeated text,
 * which the whole file shares and which stays in flash as it is; so the only memory a read
 * touches is the caller's sector. rusEFI packs its image with gzip and needs a 32 KB window
 * (and the decompressor's state) in RAM; here the packed .ini is about a quarter of the file,
 * larger than gzip would make it, and the RAM is zero.
 *
 * tools/mksecz.c makes the packed form:
 *   0   'C' 'Z' '1' 0
 *   4   length of the file (4 bytes, little endian, as everything here)
 *   8   length of the dictionary (4 bytes, at most 32256)
 *   12  CRC-32 of the file (4 bytes, for the tools and tests)
 *   16  where each piece starts, from the first piece on: 3 bytes each, one more than there
 *       are sectors (the last is the length of all pieces)
 *   ..  the dictionary, then the pieces */
#ifndef CE_SECZ_H
#define CE_SECZ_H

#include "ce_math.h"

P_BEGIN_DECLS

#define CE_SECZ_SECTOR  512u
#define CE_SECZ_MAXDICT 32256u          /* 32768 (deflate's farthest match) - a sector */
#define CE_SECZ_HEAD    16u

/* The length of the packed file, or 0xFFFFFFFF when `z` (zn bytes) is not a whole packed file.
   Nothing in a piece is checked here. */
p_u32 ce_secz_len(const unsigned char *z, p_u32 zn);
p_u32 ce_secz_crc(const unsigned char *z);
/* Unpack sector k of the file into buf (512 bytes; the rest of the last sector is zeroed).
   Returns the number of file bytes in it, or -1 when there is no such sector or its piece is
   damaged. `z` must have passed ce_secz_len. Never reads outside z or writes outside buf,
   whatever the piece holds. */
int   ce_secz_read(const unsigned char *z, p_u32 zn, p_u32 k, unsigned char *buf);

P_END_DECLS

#endif /* CE_SECZ_H */
