/** @file vo_arguments.cpp
 * @brief Единый синтаксис настроек для бортовых программ. */
#include "vo_arguments.h"
#include <unistd.h>
#include <cstring>
#include <cstdio>
#include <cctype>

/**
 * @brief Это имя файла настроек (оканчивается на .cfg)?
 * @param a слово из командной строки
 * @return 1 — да, 0 — нет
 */
static int is_cfg(const char *a)
{
    size_t n = strlen(a);
    return n > 4 && strcmp(a + n - 4, ".cfg") == 0;
}

/**
 * @brief Найти конфигурацию или исполняемый файл рядом с программой.
 * @param[in] name Имя соседнего файла.
 *
 * Путь к программе берём из /proc/self/exe — так файл найдётся, из какой бы папки ни запускали.
 * @return путь к указанному соседнему файлу
 */
std::string vo_sibling(const char *name)
{
    char exe[512];
    ssize_t n = readlink("/proc/self/exe", exe, sizeof(exe) - 1);
    if (n <= 0) return name;
    exe[n] = 0;
    std::string d(exe);
    return d.substr(0, d.rfind('/') + 1) + name;
}

/**
 * @brief Какой файл настроек читать: указанный в командной строке (`vo мой.cfg`) или по умолчанию.
 * @param argc, argv ключи командной строки
 * @return путь к файлу
 */
static std::string config_path(int argc, char **argv)
{
    for (int i = 1; i < argc; i++)
        if (is_cfg(argv[i])) return argv[i];
    return vo_sibling("vo.cfg");
}

/**
 * @brief Прочитать файл настроек: слова через пробелы и переводы строк, # — комментарий до конца строки.
 * @param path путь к файлу
 * @param[out] out слова по порядку (добавляются в конец)
 * @return 0 — прочитан, -1 — не открылся
 */
static int read_config(const std::string &path, std::vector<std::string> &out)
{
    FILE *f = fopen(path.c_str(), "r");
    if (!f) return -1;
    std::string tok;
    int c, comment = 0;
    while ((c = fgetc(f)) != EOF) {
        if (comment) { if (c == '\n') comment = 0; continue; }
        if (c == '#') { comment = 1; continue; }
        if (isspace(c)) { if (!tok.empty()) { out.push_back(tok); tok.clear(); } continue; }
        tok += (char)c;
    }
    if (!tok.empty()) out.push_back(tok);
    fclose(f);
    return 0;
}

bool vo_arguments(int argc, char **argv, std::vector<std::string> &args)
{
    // Диспетчер уже разрешил файл и добавил переопределения перед exec.
    if (argc > 1 && !strcmp(argv[1], "--vo-resolved")) {
        args.assign(argv+2, argv+argc);
        return true;
    }
    std::string cfg = config_path(argc, argv);
    if (read_config(cfg, args) == 0) fprintf(stderr, "vo: config %s\n", cfg.c_str());
    else if (cfg != vo_sibling("vo.cfg")) { fprintf(stderr, "vo: cannot read config %s\n", cfg.c_str()); return false; }
    for (int i = 1; i < argc; i++)
        if (!is_cfg(argv[i])) args.push_back(argv[i]);
    return true;
}
