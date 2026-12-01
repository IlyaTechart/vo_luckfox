/**
 * @file feature_grid.h
 * @brief Поиск точек для KLT равномерно по кадру: сетка ячеек, в каждой — несколько лучших углов.
 *
 * Зачем сетка: если брать просто «лучшие углы кадра», они часто сбиваются в одно контрастное
 * место. Тогда поворот определяется плохо, а птица или блик в этом месте портят всю оценку.
 * Сетка заставляет точки покрывать весь кадр.
 */
#ifndef FEATURE_GRID_H
#define FEATURE_GRID_H

#include <vector>
#include <opencv2/core.hpp>

#define GRID_COLS 10    ///< столбцов сетки
#define GRID_ROWS 5     ///< строк сетки
#define PER_CELL  4     ///< сколько точек держать в каждой ячейке (всего до 10·5·4 = 200)

/**
 * @brief Настройки поиска точек (можно менять до первого кадра, например из ключей vo_desktop).
 */
struct FeatureParams {
    int   detect_w;      ///< ширина копии кадра, на которой ищутся углы (320: ×1/6 от 1920; больше — мельче детали)
    float quality;       ///< порог силы угла: доля от самого сильного угла кадра (общий порог)
    float cell_quality;  ///< …или доля от самого сильного угла САМОЙ ячейки, если так порог ниже (слабые места)
    float min_eig;       ///< нижний порог силы угла — выше уровня шума (ровное место — точек нет)
    float edge_ratio;    ///< меньшее собственное число / большее не меньше этого — иначе это «край»
};

/**
 * @brief Текущие настройки поиска точек (указатель — чтобы их можно было поменять).
 */
FeatureParams *features_params(void);

/**
 * @brief Номер ячейки сетки, в которую попадает точка.
 * @param p    точка
 * @param size размер кадра
 * @return номер ячейки 0 .. GRID_COLS·GRID_ROWS − 1
 */
int features_cell(cv::Point2f p, cv::Size size);

/**
 * @brief Дополнить точки до PER_CELL в каждой ячейке сетки.
 *
 * Новые углы ищутся только в ячейках, где точек не хватает, и не ближе заданного расстояния
 * к уже имеющимся. Порог силы угла общий для кадра: в ровных ячейках точек не будет.
 * Не берутся: «края» (прямые линии — вдоль них KLT съезжает) и места у пересвеченных пятен
 * (блик лампы движется не вместе с поверхностью).
 * На полном кадре поиск идёт в два шага: по уменьшенной копии 320×180 (дёшево), затем каждый
 * угол уточняется на полном кадре (cv::cornerSubPix).
 * @param gray серый кадр
 * @param[in,out] pts точки: имеющиеся остаются, новые добавляются в конец
 * @param allow маска ячеек (GRID_COLS·GRID_ROWS): 0 — ячейку не пополнять; NULL — все ячейки
 * @param all   1 — обойти все ячейки сразу (как на первом кадре), а не CELLS_PER_CALL за вызов
 *              (аварийный поиск: точек почти нет, ждать несколько кадров нельзя)
 * @return сколько точек добавлено
 */
int features_fill(const cv::Mat &gray, std::vector<cv::Point2f> &pts, const unsigned char *allow = NULL, int all = 0);

/**
 * @brief Дать ячейке «отдых» (не искать в ней COOLDOWN кадров) — например, если поставленная там
 *        точка ни разу не нашлась на следующих кадрах (слишком слабая для KLT).
 * @param cell номер ячейки (features_cell)
 */
void features_rest(int cell);

/**
 * @brief Забыть, какие ячейки «отдыхают» (вызывать, когда кадр для поиска сменился — новый опорный).
 */
void features_reset(void);

/** @brief Проверяет новый кадр с текущими порогами, сохраняя историю действующей опоры.
 * @param[in] gray Кадр яркости CV_8UC1.
 * @param[out] pts Найденные и уточнённые углы в пикселях кадра.
 * @param[in] min_points Минимум углов до уточнения. @param[in] reduced Готовая копия или пустая матрица.
 */
void features_candidates(const cv::Mat &gray, std::vector<cv::Point2f> &pts, size_t min_points = 0,
                         const cv::Mat &reduced = {});
/** @brief Геометрия поиска при текущем detect_w. @param[in] size Полный кадр. @return Размер копии. */
cv::Size features_copy_size(cv::Size size);

/** @brief Отбирает аппаратные углы по силе, форме, пересвету, покрытию сетки и расстоянию.
 * @param[in] gray Исходная яркость. @param[in] small Копия размера features_copy_size().
 * @param[in] seeds Координаты IVE на копии. @param[in] min_points Минимум точек перед уточнением.
 * @param[in] target_points При меньшем числе углов выполняется добор в сетке.
 * @param[out] points Уточнённые координаты полного кадра.
 */
void features_from_seeds(const cv::Mat &gray, const cv::Mat &small, const std::vector<cv::Point> &seeds,
                         size_t min_points, size_t target_points, std::vector<cv::Point2f> &points);

#endif
