#ifndef SHMEM_H
#define SHMEM_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define CAT_SIZE_MB (250*1000*1000)   // size in bytes

typedef enum
{
    D,
    B,
    UI,
    I
} TYPES;

typedef union
{
    double        d;
    bool          b;
    uint32_t      ui;
    int32_t       i;
    unsigned char bytes[64];
} Value;

typedef struct
{
    char  varName[60];   // offset 0
    TYPES type;          // offset 60
    Value value;         // offset 64
} Row;

_Static_assert(sizeof(Row) == 128, "Row must be 128 bytes");

char* openCat(void);
int   closeCat(void);
void* createVariableReturnPointer(const char* cat, const char* varName, TYPES type);
void  printFirstRows(const char* cat, int num);
void printHex(const char* cat);
void printText(const char* cat);

#endif