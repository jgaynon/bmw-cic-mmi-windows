/* See asn_program.h. */
#include "asn_program.h"

#include <dirent.h>
#include <string.h>

int cic_asn_program(const char *dir)
{
    DIR *d = opendir(dir);
    struct dirent *e;
    int asn = 0;
    if (!d)
        return 0;
    while (!asn && (e = readdir(d)) != NULL)
        asn = strncmp(e->d_name, "CicHighAsn", 10) == 0;
    closedir(d);
    return asn;
}
