/* Whether this CIC runs one of the Asian programs (Second is CicHighAsn*): the car's navigation is Alpine's apnnav there.
 * 1 if dir (CIC_PROGRAM_DIR on the CIC) holds one. */
#ifndef ASN_PROGRAM_H
#define ASN_PROGRAM_H

#define CIC_PROGRAM_DIR "/usr/HBproject"

#ifdef __cplusplus
extern "C"
#endif
int cic_asn_program(const char *dir);

#endif
