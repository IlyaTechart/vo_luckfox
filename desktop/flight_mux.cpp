/** @file flight_mux.cpp
 * @brief Упаковка сырого или размеченного видео по часам камеры без перекодирования.
 */
#include "flight_mux.h"
#include <algorithm>
#include <cstdio>
#include <unistd.h>
extern "C" {
#include <libavformat/avformat.h>
#include <libavutil/intreadwrite.h>
}

/** @brief Один видеопакет соответствует одному снимку, DTS и PTS совпадают.
 * @param in Демультиплексор. @param out Открытый выход MP4. @param times Моменты кадров.
 * @return true после записи всех пакетов и индекса MP4.
 */
static bool write_frames(AVFormatContext *in, AVFormatContext *out, const std::vector<int64_t> &times)
{
    if (avformat_find_stream_info(in,nullptr)<0 || in->nb_streams!=1) return false;
    const AVCodecParameters *codec=in->streams[0]->codecpar;
    if (codec->codec_type!=AVMEDIA_TYPE_VIDEO || codec->video_delay) return false;
    AVStream *video=avformat_new_stream(out,nullptr);
    if (!video || avcodec_parameters_copy(video->codecpar,codec)<0) return false;
    video->codecpar->codec_tag=codec->codec_id==AV_CODEC_ID_HEVC ? MKTAG('h','v','c','1') : 0;
    video->time_base={1,1000000};
    AVDictionary *opt=nullptr;
    av_dict_set(&opt,"movflags","+faststart",0);
    int rc=avformat_write_header(out,&opt);
    av_dict_free(&opt);
    if (rc<0) return false;
    AVPacket *packet=av_packet_alloc();
    if (!packet) return false;
    int64_t last_duration=33333;
    size_t i=0;
    for (; i<times.size(); ++i) {
        if (av_read_frame(in,packet)<0) break;
        // На разрыве последний снятый кадр виден до следующей реальной экспозиции.
        int64_t duration=i+1<times.size()?times[i+1]-times[i]:last_duration;
        if (duration<=0) break;
        if (i+1<times.size()) last_duration=duration;
        packet->pts=packet->dts=times[i]-times.front();
        packet->duration=duration;
        packet->pos=-1;
        av_packet_rescale_ts(packet,AVRational{1,1000000},video->time_base);
        if (av_interleaved_write_frame(out,packet)<0) break;
    }
    av_packet_free(&packet);
    return i==times.size() && av_write_trailer(out)>=0;
}

bool flight_mux(const std::string &input, const std::string &output, const std::vector<int64_t> &times)
{
    if (times.empty()) return false;
    std::string temp=output+".XXXXXX";
    int fd=mkstemp(temp.data());
    if (fd<0) return false;
    close(fd);
    AVFormatContext *in=nullptr,*out=nullptr;
    bool ok=avformat_open_input(&in,input.c_str(),nullptr,nullptr)>=0 &&
            avformat_alloc_output_context2(&out,nullptr,"mp4",temp.c_str())>=0 &&
            avio_open(&out->pb,temp.c_str(),AVIO_FLAG_WRITE)>=0 && write_frames(in,out,times);
    if (out && out->pb && avio_closep(&out->pb)<0) ok=false;
    avformat_free_context(out);
    avformat_close_input(&in);
    if (ok && rename(temp.c_str(),output.c_str())==0) return true;
    fprintf(stderr,"flight_mux: cannot write %s from %s\n",output.c_str(),input.c_str());
    unlink(temp.c_str());
    return false;
}
