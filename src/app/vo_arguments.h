/** @file vo_arguments.h
 * @brief Загрузка единого файла настроек и переопределений командной строки. */
#pragma once
#include <string>
#include <vector>
/** @brief Найти соседний с программой файл. @param name Имя файла. @return Путь. */
std::string vo_sibling(const char *name);
/** @brief Собрать настройки в порядке применения. @param argc Число аргументов.
 * @param argv Аргументы запуска. @param[out] args Слова конфигурации и командной строки.
 * @return false при ошибке чтения указанного файла. */
bool vo_arguments(int argc, char **argv, std::vector<std::string> &args);
