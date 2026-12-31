/* sim_main.c - the command line. Nothing to edit here to add a test or a
 * controller: see tests.c and controllers/my_controller.c. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "ShMem.h"
#include "harness.h"

static void usage(FILE* f)
{
    fprintf(f,
        "usage: ./build/sim [options] [test ...]      no test names = run them all\n"
        "  test                 a name, part of a name, or a number from --list\n"
        "  -l, --list           show the tests and controllers\n"
        "  -c, --controller C   controller to fly (default: reference)\n"
        "      --log            write a CSV per test to build/logs/\n"
        "      --seed N         random seed; repeats one Monte Carlo flight\n"
        "  -h, --help\n"
        "exit code: 0 = all as expected, 1 = something failed, 2 = bad command\n");
}

static void list(void)
{
    printf("Tests:\n");
    for (int i = 0; i < test_count; i++) {
        printf("  %2d  %-20s %s", i + 1, tests[i].name, tests[i].purpose);
        if (tests[i].controller) printf(" [always %s]", tests[i].controller->name);
        putchar('\n');
    }
    printf("\nControllers:\n");
    for (int i = 0; all_controllers[i]; i++)
        printf("  %-20s %s\n", all_controllers[i]->name, all_controllers[i]->description);
}

static const Controller* find_controller(const char* name)
{
    for (int i = 0; all_controllers[i]; i++)
        if (strcmp(all_controllers[i]->name, name) == 0) return all_controllers[i];
    return NULL;
}

/* A whole number of at least 1. Returns 0 if `text` is not one. */
static uint32_t parse_number(const char* text)
{
    char* end;
    if (text[0] < '0' || text[0] > '9') return 0;
    unsigned long long n = strtoull(text, &end, 10);
    return *end == '\0' && n <= UINT32_MAX ? (uint32_t)n : 0;
}

/* Marks the tests `text` refers to. False if there are none. */
static bool select_tests(const char* text, bool selected[])
{
    uint32_t number = parse_number(text);
    if (number >= 1 && number <= (uint32_t)test_count) return selected[number - 1] = true;

    for (int i = 0; i < test_count; i++)            /* an exact name wins */
        if (strcmp(tests[i].name, text) == 0) return selected[i] = true;

    bool found = false;
    for (int i = 0; i < test_count; i++)
        if (text[0] && strstr(tests[i].name, text)) selected[i] = found = true;
    return found;
}

static bool names_are_unique(void)
{
    for (int i = 0; i < test_count; i++) {
        if (!tests[i].name || !tests[i].purpose || !tests[i].name[0]
            || strpbrk(tests[i].name, " /")) {
            fprintf(stderr, "tests.c: test %d needs a .purpose and a .name without spaces or /\n", i + 1);
            return false;
        }
        for (int j = 0; j < i; j++)
            if (strcmp(tests[i].name, tests[j].name) == 0) {
                fprintf(stderr, "tests.c: two tests are called \"%s\"\n", tests[i].name);
                return false;
            }
    }
    return true;
}

/* Fills in what the command line asks for. Returns an exit code, or -1 to go on. */
static int parse(int argc, char** argv, RunOptions* options, bool selected[], bool* any)
{
    for (int i = 1; i < argc; i++) {
        const char* a = argv[i];
        const char* value = i + 1 < argc ? argv[i + 1] : "";
        if (!strcmp(a, "-h") || !strcmp(a, "--help")) { usage(stdout); return 0; }
        else if (!strcmp(a, "-l") || !strcmp(a, "--list")) { list(); return 0; }
        else if (!strcmp(a, "--log")) options->log = true;
        else if (!strcmp(a, "-c") || !strcmp(a, "--controller")) {
            options->controller = find_controller(value);
            if (!options->controller) {
                fprintf(stderr, "no controller called \"%s\"; try --list\n", value);
                return 2;
            }
            i++;
        } else if (!strcmp(a, "--seed")) {
            options->seed = parse_number(value);
            if (!options->seed) {
                fprintf(stderr, "--seed needs a whole number, 1 or more\n");
                return 2;
            }
            i++;
        } else if (a[0] == '-') {
            fprintf(stderr, "unknown option %s\n", a);
            usage(stderr);
            return 2;
        } else {
            if (!select_tests(a, selected)) {
                fprintf(stderr, "no test matches \"%s\"; try --list\n", a);
                return 2;
            }
            *any = true;
        }
    }
    return -1;
}

int main(int argc, char** argv)
{
    RunOptions options = {0};
    if (!names_are_unique()) return 2;
    bool* selected = calloc((size_t)test_count, sizeof *selected);
    if (!selected) return 2;
    bool any = false;
    int code = parse(argc, argv, &options, selected, &any);
    if (code >= 0) { free(selected); return code; }

    char* cat = openCat();                  /* the shared memory */
    if (!cat || lockCat() != 0) {
        fprintf(stderr, "could not open shared memory\n");
        free(selected);
        return 2;
    }

    int count[3] = {0};
    for (int i = 0; i < test_count; i++)
        if (!any || selected[i]) {
            count[run_test(cat, &tests[i], &options)]++;
            fflush(stdout);
        }
    free(selected);

    printf("\n%d passed, %d failed as expected (XFAIL), %d FAILED\n",
           count[TEST_PASSED], count[TEST_FAILED_AS_EXPECTED], count[TEST_FAILED]);
    printf("Reminder: rocket.c holds PLACEHOLDER numbers until you replace them with measurements.\n");
    return count[TEST_FAILED] ? 1 : 0;
}
