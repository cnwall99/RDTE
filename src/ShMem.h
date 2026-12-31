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

/* The shared memory is called /RDTE_SHMEM1, or whatever the environment
   variable RDTE_CAT says (it must start with a slash). */
char* openCat(void);
int   closeCat(void);

/* Whoever WRITES the simulation must hold this lock, or two runs would
   overwrite each other. Waits until it is free; released when the program
   ends. Programs that only read do not need it. Call after openCat.
   0 on success. */
int   lockCat(void);

void* createVariableReturnPointer(const char* cat, const char* varName, TYPES type);
void  printFirstRows(const char* cat, int num);
void printHex(const char* cat);
void printText(const char* cat);

#endif
