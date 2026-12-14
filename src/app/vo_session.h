/** @file vo_session.h
 * @brief Сеанс платы от захвата камеры до завершения всех писателей полётных журналов.
 */
#pragma once
#include <string>

/** @brief Владелец блокировки платы и обоих клиентов IPC. Объект принадлежит главному потоку vo. */
class VoSession {
public:
    VoSession() = default;
    VoSession(const VoSession &) = delete;
    VoSession &operator=(const VoSession &) = delete;
    /** @brief Ждёт завершения дочерних процессов и освобождает блокировку, включая ранний выход из main. */
    ~VoSession();

    /** @brief Захватывает блокировку до открытия файлов записи. Файл остаётся на месте между запусками.
     * @param[in] lock_path Файл flock на плате или стенде.
     * @param[in] directory Каталог новой записи или пустая строка для просмотра.
     * @return true при получении блокировки и отсутствии журналов другого сеанса.
     */
    bool acquire(const char *lock_path, const char *directory);

    /** @brief Запускает поставщиков датчиков в одном каталоге записи.
     * @param[in] range_uart UART дальномера. @param[in] endpoint Сокет приёмника дальномера.
     * @param[in] fc_uart UART контроллера или пустая строка при отключении.
     * @param[in] baud Скорость ФК в бодах. @param[in] roll Знак крена. @param[in] pitch Знак тангажа.
     * @return true при запуске клиента ФК. Камера может работать при отсутствии датчиков.
     */
    bool start_sensors(const char *range_uart, const char *endpoint,
                       const char *fc_uart, int baud, int roll, int pitch);
    /** @brief Завершить службы и доставить остатки журналов до закрытия файлов. */
    void stop_sensors();
private:
    std::string rec_dir;       ///< Единый каталог для обоих поставщиков.
    int lock_fd = -1;          ///< Удерживается до выхода всех писателей.
    bool range_started = false; ///< Этому сеансу принадлежит клиент RF.
    bool fc_started = false;    ///< Этому сеансу принадлежит клиент FC02.
};
