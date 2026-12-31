#define _DEFAULT_SOURCE          // for flock
#define _POSIX_C_SOURCE 200809L

#include <ctype.h>
#include <errno.h>
#include <fcntl.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/file.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <unistd.h>

#include "ShMem.h"

static const char* catName(void)
{
    const char* name = getenv("RDTE_CAT");
    return name && name[0] ? name : "/RDTE_SHMEM1";
}

char* openCat(void)
{
    int fd = shm_open(catName(), O_CREAT | O_RDWR, 0666);
    if (fd == -1) {
        perror("shm_open");
        return NULL;
    }

    if (ftruncate(fd, CAT_SIZE_MB) == -1) {
        perror("ftruncate");
        close(fd);
        return NULL;
    }

    void* cat = mmap(NULL, CAT_SIZE_MB, PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
    close(fd);   // the mapping stays valid

    if (cat == MAP_FAILED) {
        perror("mmap");
        return NULL;
    }
    return cat;
}

int closeCat(void)
{
    return shm_unlink(catName());
}

int lockCat(void)
{
    int fd = shm_open(catName(), O_RDWR, 0666);   // stays open: closing it unlocks
    if (fd == -1) {
        perror("shm_open");
        return -1;
    }

    if (flock(fd, LOCK_EX | LOCK_NB) == 0) return 0;
    if (errno == EWOULDBLOCK) {
        fprintf(stderr, "Another run is using %s; waiting for it to finish. "
                        "(To run both at once: RDTE_CAT=/other ./build/sim ...)\n", catName());
        int result;
        do result = flock(fd, LOCK_EX); while (result == -1 && errno == EINTR);
        if (result == 0) return 0;
    }
    perror("flock");
    close(fd);
    return -1;
}

// Names must not be empty: an empty name marks a free row
void* createVariableReturnPointer(const char* cat, const char* varName, TYPES type)
{
    Row* rows = (Row*)cat;
    size_t len = strlen(varName);

    if (len == 0 || len >= sizeof rows->varName) return NULL;

    for (size_t i = 0; i < CAT_SIZE_MB / sizeof(Row); i++)
    {
        if (rows[i].varName[0] == '\0')
        {
            memcpy(rows[i].varName, varName, len + 1);
            rows[i].type = type;
            return &rows[i].value;
        }
    }
    return NULL;   // full
}

void printFirstRows(const char* cat, int num)
{
    const Row* rows = (const Row*)cat;

    for (int i = 0; i < num; i++)
    {
        const Row* r = &rows[i];
        if (r->varName[0] == '\0') continue;   // skip empty rows

        printf("%u: %s = ", i, r->varName);

        switch (r->type)
        {
            case D:  printf("%f\n", r->value.d); break;
            case B:  printf("%s\n", r->value.b ? "true" : "false"); break;
            case UI: printf("%u\n", (unsigned)r->value.ui); break;
            case I:  printf("%d\n", (int)r->value.i); break;
            default: printf("(unknown type)\n"); break;
        }
    }
}

void printHex(const char* cat)
{
    const unsigned char* p = (const unsigned char*)cat;

    for (int i = 0; i < 1000; i++)
    {
        printf("%02x ", p[i]);
        if ((i + 1) % 128 == 0) putchar('\n');
    }
    putchar('\n');
}

void printText(const char* cat)
{
    const unsigned char* p = (const unsigned char*)cat;

    for (size_t i = 0; i < 1000; i++)
    {
        putchar(isprint(p[i]) ? p[i] : '.');
        if ((i + 1) % 128 == 0) putchar('\n');
    }
    putchar('\n');
}
