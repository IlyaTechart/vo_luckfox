/** @file vo_launch.cpp
 * @brief Запускает один выбранный одометр до открытия камеры и UART. */
#include "vo_arguments.h"
#include <cstdio>
#include <unistd.h>

/** @brief Выбрать последний ключ режима, сохранить PID, сигналы и каналы ввода-вывода.
 * @param argc Количество аргументов. @param argv Ключи и необязательный файл .cfg.
 * @return 1 при ошибке, при успехе управление получает выбранный процесс. */
int main(int argc, char **argv)
{
    std::vector<std::string> args;
    if (!vo_arguments(argc, argv, args)) return 1;
    std::string mode = "phase";
    for (size_t i = 0; i < args.size(); ++i) {
        if (args[i] != "-vo-mode" && args[i] != "--vo-mode") continue;
        if (++i == args.size() || (args[i] != "klt" && args[i] != "phase" && args[i] != "ccorr" && args[i] != "height")) {
            fprintf(stderr, "vo: -vo-mode expects phase, klt or ccorr\n");
            return 1;
        }
        mode = args[i] == "height" ? "phase" : args[i]; // Совместимость со старыми записями.
    }
    std::string path = vo_sibling(("vo_" + mode).c_str());
    char resolved[] = "--vo-resolved";
    std::vector<char *> command = {argv[0], resolved};
    for (auto &arg : args) command.push_back(arg.data());
    command.push_back(nullptr);
    execv(path.c_str(), command.data());
    perror(path.c_str());
    return 1;
}
