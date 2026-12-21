/** @file tracker_options.inc
 * @brief Общий разбор параметров фазовой корреляции и фильтра IMU. */
int tracker_option(const char *key, const char *value)
{
    while (*key == '-') key++;
    if (!strcmp(key, "vo-mode")) {
#if defined(VO_USE_CCORR) || defined(VO_MULTI_REPLAY) || defined(VO_ORTHO_KLT) || defined(VO_ORTHO_ZNCC)
        // На стенде двоичный файл уже выбран. Исторический vo.cfg может содержать другой метод.
        return !strcmp(value,"ccorr") || !strcmp(value,"phase") || !strcmp(value,"height") ||
               !strcmp(value,"klt") ? 1 : -1;
#else
        if (strcmp(value,"phase")) {
            if (strcmp(value,"klt") && strcmp(value,"height")) return -1;
            fprintf(stderr,"vo: obsolete vo-mode %s, using phase\n",value);
        }
        return 1;
#endif
    }
    if (!strcmp(key,"phase-pyramid")) {
        if (strcmp(value,"0") && strcmp(value,"1")) return -1;
        tracker_params()->phase_pyramid=value[0]=='1';
        return 1;
    }
    if (strcmp(key,"gyro-bias-y") && strcmp(key,"gyro-bias-z") &&
        strcmp(key,"vo-height") && strcmp(key,"phase-width") && strcmp(key,"phase-response") &&
        strcmp(key,"phase-overlap") && strcmp(key,"phase-crop") && strcmp(key,"phase-psr") &&
        strcmp(key,"tilt-filter-ms") && strcmp(key,"phase-response-auto") && strcmp(key,"ccorr-min-peak-gap")) return 0;
    char *end = NULL;
    double v = strtod(value,&end);
    if (!*value || *end || !std::isfinite(v)) return -1;
    if (!strcmp(key,"gyro-bias-y") || !strcmp(key,"gyro-bias-z")) {
        if (std::fabs(v) > .1) return -1; // Защита от ввода градусов вместо рад/с.
        (!strcmp(key,"gyro-bias-y") ? tracker_params()->gyro_bias_y : tracker_params()->gyro_bias_z) = v;
    }
    else if (!strcmp(key,"vo-height")) { if (v<=0) return -1; /* Старый конфиг: высота больше не выбирает метод. */ }
    else if (!strcmp(key,"phase-width")) { if (v<32 || v>512 || v!=floor(v)) return -1; tracker_params()->phase_width=v; }
    else if (!strcmp(key,"tilt-filter-ms")) {
        if (v<0 || v>std::numeric_limits<float>::max()) return -1;
        tracker_params()->tilt_filter_ms=static_cast<float>(v);
    }
    else if (!strcmp(key,"ccorr-min-peak-gap")) {
        if (v<0 || v>2) return -1;
        tracker_params()->ccorr_min_peak_gap=v;
    }
    else if (!strcmp(key,"phase-response-auto")) {
        if (v<0 || v>std::numeric_limits<float>::max()) return -1;
        tracker_params()->phase_response_auto=static_cast<float>(v);
    }
    else if (!strcmp(key,"phase-psr")) { if (v<0) return -1; tracker_params()->phase_psr=v; }
    else {
        if (v<0 || v>1) return -1;
        if (!strcmp(key,"phase-response")) tracker_params()->phase_response=v;
        if (!strcmp(key,"phase-overlap")) tracker_params()->phase_overlap=v;
        if (!strcmp(key,"phase-crop")) tracker_params()->phase_crop=v;
    }
    return 1;
}
