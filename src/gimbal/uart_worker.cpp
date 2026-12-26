// P1-B: single-owner Linux UART worker. The only physical profile is a
// fixed, reviewed hold. Nonzero input exists exclusively inside a PTY test.
#include "control/gate.hpp"
#include "gimbal/session.hpp"

#include <algorithm>
#include <array>
#include <cerrno>
#include <csignal>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

#include <fcntl.h>
#include <sys/epoll.h>
#include <sys/file.h>
#include <sys/ioctl.h>
#include <sys/timerfd.h>
#include <termios.h>
#include <unistd.h>

namespace {
using namespace pocket::xf;
using pocket::control::AxisRates;
enum class Profile { hold, cancel, dual_cancel, soft_limit };
using Ns = std::uint64_t;
constexpr Ns second = 1000000000, period = 10000000;
volatile std::sig_atomic_t stopped = 0;
void on_signal(int) { stopped = 1; }

Ns now() {
    timespec t{};
    if (clock_gettime(CLOCK_MONOTONIC, &t)) throw std::runtime_error("clock");
    return static_cast<Ns>(t.tv_sec)*second+t.tv_nsec;
}
timespec ts(Ns t) { return {static_cast<time_t>(t/second),static_cast<long>(t%second)}; }
void check(bool ok, const char* msg) { if (!ok) throw std::runtime_error(msg); }
struct Fd {
    int fd;
    explicit Fd(int n) : fd(n) { check(n >= 0, "open_fd"); }
    Fd(const Fd&) = delete;
    ~Fd() { close(fd); }
};
struct Serial {
    Fd handle;
    termios saved{};
    explicit Serial(int fd) : handle(fd) {
        check(flock(fd, LOCK_EX|LOCK_NB)==0 && ioctl(fd,TIOCEXCL)==0,"exclusive");
        check(tcgetattr(fd,&saved)==0,"getattr");
        auto settings = saved;
        cfmakeraw(&settings);
        settings.c_cflag &= ~(CRTSCTS|CSTOPB|PARENB|CSIZE);
        settings.c_cflag |= CS8|CLOCAL|CREAD;
        settings.c_cc[VMIN]=1;
        settings.c_cc[VTIME]=0;
        check(cfsetspeed(&settings,B115200)==0 && tcsetattr(fd,TCSANOW,&settings)==0,"setattr");
    }
    ~Serial() {
        tcsetattr(handle.fd,TCSANOW,&saved);
        ioctl(handle.fd,TIOCNXCL);
    }
};
struct Sent { Ns due,before,end,ticks; Request raw; };
struct Received { Ns when; Reply raw; };
struct Event { Ns when; const char* type; Ns value; };
struct Trace {
    std::vector<Sent> tx;
    std::vector<Received> rx;
    std::vector<Event> events;
    std::vector<std::uint8_t> stream;
    Ns start{}, end{}, drain{};
    int seconds;
    bool physical;
    explicit Trace(bool device) : seconds(device ? 600 : 1), physical(device) {
        auto n = seconds*100+200;
        tx.reserve(n); rx.reserve(n); stream.reserve(n*32); events.reserve(n);
    }
    void event(const char* label, Ns value=0) {
        if (events.size()<events.capacity()) events.push_back({now(),label,value});
    }
    template<class Bytes>
    static void hex(std::ofstream& file,const Bytes& bytes) {
        constexpr char chars[]="0123456789abcdef";
        for (auto b: bytes) file << chars[b>>4] << chars[b&15];
        file << '\n';
    }
    void save(const char* status) {
        event("save_begin");
        std::ofstream a("tx.csv"),b("rx.csv"),c("events.csv"),d("rx.bin",std::ios::binary);
        a << "seq,due_ns,before_ns,tx_end_ns,expirations,hex\n";
        b << "seq,rx_ns,hex\n";
        c << "time_ns,event,value\n";
        std::size_t i=0;
        for (const auto& t: tx) {
            a << i++ << ',' << t.due << ',' << t.before << ',' << t.end << ',' << t.ticks << ',';
            hex(a,t.raw);
        }
        i=0;
        for (const auto& r: rx) { b << i++ << ',' << r.when << ','; hex(b,r.raw); }
        for (const auto& e: events) c << e.when << ',' << e.type << ',' << e.value << '\n';
        d.write(reinterpret_cast<const char*>(stream.data()),stream.size());
        a.close(); b.close(); c.close(); d.close();
        check(a && b && c && d,"trace_write");
        std::ofstream meta("run.json");
        meta << "{\"mode\":\"" << (physical?"x5":"pty") << "\",\"duration_s\":" << seconds
             << ",\"start_ns\":" << start << ",\"end_ns\":" << end << ",\"drain_ns\":" << drain
             << ",\"status\":\"" << status << "\"}\n";
        meta.close();
        check(meta.good(),"metadata_write");
    }
};

void worker(Trace& log,int fd,Profile profile) {
    Serial serial(fd);
    int count=0;
    check(ioctl(fd,FIONREAD,&count)==0 && !count,"dirty_input");
    check(ioctl(fd,TIOCOUTQ,&count)==0 && !count,"dirty_output");
    Fd timer(timerfd_create(CLOCK_MONOTONIC,TFD_NONBLOCK|TFD_CLOEXEC));
    Fd poller(epoll_create1(EPOLL_CLOEXEC));
    auto watch = [&](int which,int op,std::uint32_t mask) {
        epoll_event e{}; e.events=mask; e.data.fd=which;
        check(epoll_ctl(poller.fd,op,which,&e)==0,"epoll_ctl");
    };
    watch(fd,EPOLL_CTL_ADD,EPOLLIN);
    watch(timer.fd,EPOLL_CTL_ADD,EPOLLIN);
    Tx base{};
    base.ctrl={0x90,0x90,0x08};
    const auto hold=encode(base);
    check(hold[38]==0xee && hold[39]==0x47,"hold_crc");
    Session link;
    link.begin(base);
    const bool simulate=profile!=Profile::hold;
    const bool soft_limit=profile==Profile::soft_limit;
    pocket::control::GateConfig config;
    config.allowed={simulate,profile==Profile::dual_cancel || soft_limit};
    // Preserve the original pitch-only PTY step of 5 units per 10 ms.
    if (profile==Profile::cancel) config.pitch.max_accel_ddeg_s2=500;
    if (soft_limit) {
        config.yaw.min_joint_cdeg=-500;
        config.yaw.max_joint_cdeg=500;
        config.yaw.soft_limit_enabled=true;
    }
    pocket::control::Gate gate(config);
    std::optional<PendingWrite> pending;
    AxisRates out{};
    Sent packet{};
    Ns sent_bytes=0;
    bool deferred=false, armed=false, cancelled=false;
    log.start=now();
    gate.connect(log.start);
    log.event("observe",gate.epoch());
    auto finish=log.start+log.seconds*second;
    Ns due=log.start+2000000;
    itimerspec ticks{ts(period),ts(due)};
    check(timerfd_settime(timer.fd,TFD_TIMER_ABSTIME,&ticks,nullptr)==0,"timer_start");
    auto receive = [&]() {
        std::array<std::uint8_t,512> buf{};
        for (int i=0;i<8;++i) {
            auto n=read(fd,buf.data(),buf.size());
            if (n<0 && (errno==EAGAIN || errno==EWOULDBLOCK)) break;
            if (n<0 && errno==EINTR) continue;
            check(n>0,"rx_disconnect");
            const auto t=now();
            check(log.stream.size()+n<=log.stream.capacity(),"rx_overflow");
            for (int j=0;j<n;++j) {
                log.stream.push_back(buf[j]);
                const auto errors=link.crc_errors();
                if (!link.push(buf[j],t)) {
                    if (link.crc_errors()!=errors) log.event("bad_crc",link.crc_errors());
                    continue;
                }
                Received rec{t,{}};
                std::copy_n(log.stream.end()-26,26,rec.raw.begin());
                check(log.rx.size()<log.rx.capacity(),"reply_overflow");
                log.rx.push_back(rec);
                const auto& r=*link.last();
                const pocket::control::JointAngles joints{r.data[6],r.data[8]};
                const bool good=r.hw==0 && r.inv==1 && r.mode==4 && r.cmd_status!=2 &&
                    (!log.physical || (r.fw==0x26 && std::abs(joints.yaw_cdeg)<=300 &&
                        std::abs(joints.pitch_cdeg)<=600 && std::abs(r.data[7])<=600));
                const auto epoch=gate.epoch();
                gate.feedback(t,good,joints);
                check(good,"unsafe_feedback");
                check(!gate.faulted(),"late_feedback");
                if (soft_limit && armed && gate.epoch()!=epoch) {
                    cancelled=true;
                    log.event("soft_limit",gate.epoch());
                }
                if (log.rx.size()==1) log.event("feedback_ready");
            }
        }
    };
    while (!log.end || now()<finish+50000000) {
        if (stopped) { gate.cancel(); throw std::runtime_error("interrupted"); }
        epoll_event events[2]{};
        int n=epoll_wait(poller.fd,events,2,10);
        if (n<0 && errno==EINTR) continue;
        check(n>=0,"epoll_wait");
        bool tick=false, writable=false;
        for (int i=0;i<n;++i) {
            auto flags=events[i].events;
            check(!(flags&(EPOLLERR|EPOLLHUP)),"hangup");
            if (events[i].data.fd==timer.fd) tick=true;
            else {
                if (flags&EPOLLIN) receive();
                writable=flags&EPOLLOUT;
            }
        }
        if (now()>=finish) {
            if (!log.end) {
                gate.cancel();
                check(!pending,"pending_at_end");
                log.end=now();
                log.event("drain");
            }
            continue;
        }
        if (tick) {
            Ns skipped=0;
            check(read(timer.fd,&skipped,sizeof(skipped))==sizeof(skipped),"timer_read");
            check(!pending,"write_deadline");
            const auto when=now();
            if (skipped>1) log.event("overrun",skipped);
            if (simulate && !armed && when>=log.start+100000000) {
                armed=gate.arm(gate.epoch(),when);
                const AxisRates requested{5,static_cast<std::int16_t>(config.allowed.yaw ? 7 : 0)};
                check(armed && gate.submit(gate.epoch(),requested,when,when+150000000),"sim_arm");
                log.event("sim_arm",gate.epoch());
            }
            if (simulate && !soft_limit && armed && !cancelled && when>=log.start+180000000) {
                gate.cancel(); cancelled=true;
                log.event("sim_cancel",gate.epoch());
            }
            out=gate.decide(when,skipped);
            check(!gate.faulted(),"feedback_timeout");
            auto raw=link.heartbeat();
            if (simulate && (out.pitch || out.yaw)) {
                auto intent=base;
                intent.value[0]=0;
                intent.value[1]=out.pitch;
                intent.value[2]=out.yaw;
                raw=encode(intent);
            }
            check(!log.physical || (raw==hold && out.pitch==0 && out.yaw==0),"hold_only");
            packet={due+(skipped-1)*period,now(),0,skipped,raw};
            due+=skipped*period;
            if (packet.before>=finish) continue;
            sent_bytes=0;
            pending.emplace(raw);
            writable=true;
        }
        if (pending && writable) {
            const bool valid=gate.valid_for_write(now(),out);
            check(!gate.faulted(),"feedback_timeout");
            check(!stopped && (packet.raw==hold || (simulate && valid)),"revoked_write");
            auto result=pending->step([&](const auto* data,std::size_t len) {
                auto written=write(fd,data,len);
                if (written>0) sent_bytes+=written;
                return written;
            });
            const auto written_at=now();
            check(result!=PendingWrite::Result::disconnected,"write_error");
            if (result==PendingWrite::Result::complete) {
                packet.end=written_at;
                if (!log.tx.empty() && packet.end-log.tx.back().end>2*period)
                    log.event("long_gap_ns",packet.end-log.tx.back().end);
                log.tx.push_back(packet);
                if (soft_limit && cancelled && packet.raw==hold) finish=written_at;
                pending.reset();
                if (deferred) watch(fd,EPOLL_CTL_MOD,EPOLLIN);
                deferred=false;
            } else {
                log.event("partial_bytes",sent_bytes);
                if (!deferred) watch(fd,EPOLL_CTL_MOD,EPOLLIN|EPOLLOUT);
                deferred=true;
            }
        }
    }
    log.event("loop_done");
    receive();
    log.drain=now();
    check(!log.rx.empty() && log.rx.back().when+30000000>=finish,"stale_end");
    check(log.rx.size()<=log.tx.size(),"unexpected_rx");
    gate.disconnect();
    link.disconnect();
    log.event("close");
}
}

int main(int argc,char** argv) {
    try {
        bool physical=false;
        Profile profile=Profile::hold;
        int fd=-1;
        if (argc==3) {
            const std::string mode=argv[1];
            if (mode=="--pty-cancel") profile=Profile::cancel;
            else if (mode=="--pty-dual-cancel") profile=Profile::dual_cancel;
            else if (mode=="--pty-soft-limit") profile=Profile::soft_limit;
            else check(mode=="--pty","no_valid_profile");
            fd=std::stoi(argv[2]);
            const char* path=ttyname(fd);
            check(path && std::string(path).rfind("/dev/pts/",0)==0,"not_pty");
            check(fcntl(fd,F_SETFL,O_NONBLOCK)==0,"nonblock");
        }
#ifdef POCKET_X5_HOLD
        else if (argc==2 && std::string(argv[1])=="--supervised-ttyS1-909008") {
            physical=true;
        }
#endif
        else throw std::runtime_error("no_valid_profile");
        for (auto file: {"run.json","tx.csv","rx.csv","rx.bin","events.csv"})
            check(!std::filesystem::exists(file),"output_exists");
        std::signal(SIGINT,on_signal);
        std::signal(SIGTERM,on_signal);
        Trace trace(physical);
        if (physical) fd=open("/dev/ttyS1",O_RDWR|O_NONBLOCK|O_NOCTTY|O_CLOEXEC|O_NOFOLLOW);
        try {
            worker(trace,fd,profile);
        } catch (const std::exception& e) {
            if (!trace.end) trace.end=now();
            trace.drain=now();
            trace.event("fault");
            trace.save(e.what());
            throw;
        }
        trace.save("ok");
        std::cout << "tx=" << trace.tx.size() << " rx=" << trace.rx.size() << " status=ok\n";
    } catch (const std::exception& e) {
        std::cerr << "P1-B failure " << e.what() << '\n';
        return 1;
    }
}
