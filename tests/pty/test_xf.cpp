#include "gimbal/session.hpp"

#include <algorithm>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>

#include <fcntl.h>
#include <poll.h>
#include <pty.h>
#include <termios.h>
#include <unistd.h>

using namespace pocket::xf;

#define CHECK(cond) do { if (!(cond)) throw std::runtime_error(#cond); } while (false)

template<class Buffer>
Buffer parse(const std::string& text) {
    Buffer bytes{};
    CHECK(text.size() == bytes.size()*2);
    for (std::size_t i = 0; i < bytes.size(); ++i)
        bytes[i] = static_cast<std::uint8_t>(std::stoul(text.substr(i*2, 2), nullptr, 16));
    return bytes;
}

std::vector<Reply> fixtures(const char* path) {
    std::ifstream stream(path);
    std::vector<Reply> replies;
    int requests = 0;
    std::string line;
    while (std::getline(stream, line)) {
        if (line.empty() || line[0] == '#') continue;
        std::istringstream in(line);
        std::string name, dir, hex;
        CHECK(in >> name >> dir >> hex);
        auto field = [&](long long actual) {
            long long expected;
            CHECK(in >> expected);
            CHECK(actual == expected);
        };
        if (dir == "tx") {
            auto raw = parse<Request>(hex);
            auto t = decode_tx(raw);
            CHECK(t && encode(*t) == raw);
            field(t->cmd); field(t->aux);
            for (int i = 0; i < 3; ++i) { field(t->ctrl[i]); field(t->value[i]); }
            field(t->uav_flags);
            for (auto v : t->uav) field(v);
            for (auto v : t->camera) field(v);
            raw[5] ^= 1;
            CHECK(!decode_tx(raw));
            ++requests;
        } else {
            CHECK(dir == "rx");
            replies.push_back(parse<Reply>(hex));
            auto r = decode_rx(replies.back());
            CHECK(r);
            field(r->fw); field(r->hw); field(r->inv); field(r->mode);
            field(r->temp_ready); field(r->cmd_status); field(r->cmd_value);
            for (auto v : r->data) field(v);
        }
        std::string trailing;
        CHECK(!(in >> trailing));
    }
    CHECK(requests == 2 && replies.size() == 17);
    std::cout << "fixtures tx=2 rx=17 fields=all\n";
    return replies;
}

Tx centered() {
    Tx t{};
    t.ctrl = {0x90, 0x90, 0x08};
    return t;
}

int feed(Session& s, const std::uint8_t* data, std::size_t size, std::uint64_t time) {
    int count = 0;
    for (std::size_t i = 0; i < size; ++i) count += s.push(data[i], time);
    return count;
}

void fragments(const std::vector<Reply>& replies) {
    int splits = 0;
    for (const auto& raw : replies) {
        for (std::size_t k = 1; k < raw.size(); ++k) {
            Session s;
            s.begin(centered());
            CHECK(feed(s, raw.data(), k, 10) == 0 && !s.received_ns());
            CHECK(feed(s, raw.data()+k, raw.size()-k, 20) == 1);
            CHECK(s.received_ns() == 20 && s.last()->data == decode_rx(raw)->data);
            ++splits;
        }
    }
    Session s;
    s.begin(centered());
    std::vector<std::uint8_t> joined{0x12,0xb5,0xb5};
    for (const auto& r : replies) joined.insert(joined.end(), r.begin(), r.end());
    CHECK(feed(s, joined.data(), joined.size(), 30) == 17);
    auto bad = replies.front();
    bad[12] ^= 1;
    CHECK(feed(s, bad.data(), bad.size(), 40) == 0);
    CHECK(s.crc_errors() == 1 && s.received_ns() == 30);
    CHECK(feed(s, replies.front().data(), 26, 50) == 1 && s.received_ns() == 50);
    CHECK(feed(s, bad.data(), 13, 60) == 0);
    CHECK(feed(s, replies.front().data(), 26, 70) == 1 && s.received_ns() == 70);
    CHECK(s.crc_errors() == 2);
    std::cout << "split_points=" << splits << " joined=17 crc_errors=2 recovered=2\n";
}

void modes(const std::vector<Reply>& replies) {
    Session s;
    auto base = centered();
    base.cmd = 7;
    s.begin(base);
    CHECK(s.manual_once()[2] == 0x20);
    CHECK(s.heartbeat()[2] == 0 && s.heartbeat()[10] == 8);
    CHECK(feed(s, replies.back().data(),26,1) == 1 && s.ack() == Session::Ack::pending);
    CHECK(feed(s, replies.front().data(),26,2) == 1 && s.ack() == Session::Ack::accepted);
    CHECK(s.manual_once()[2] == 0x21);
    CHECK(s.heartbeat()[2] == 1 && s.heartbeat()[10] == 8);
    s.disconnect();
    CHECK(!s.last() && !s.received_ns() && s.ack() == Session::Ack::idle);
    bool blocked = false;
    try { s.heartbeat(); } catch (const std::logic_error&) { blocked = true; }
    CHECK(blocked);
    std::cout << "manual_ack=1 trigger_wrap=1 repeated_home=0 disconnected_inhibited=1\n";
}

void pty(const Reply& reply) {
    int master, slave;
    CHECK(openpty(&master, &slave, nullptr, nullptr, nullptr) == 0);
    termios attr{};
    CHECK(tcgetattr(slave, &attr) == 0);
    cfmakeraw(&attr);
    CHECK(cfsetspeed(&attr, B115200) == 0);
    CHECK(tcsetattr(slave,TCSANOW,&attr) == 0);
    CHECK(fcntl(slave,F_SETFL,O_NONBLOCK) == 0);
    Session s;
    s.begin(centered());
    auto request = s.manual_once();
    std::uint8_t byte;
    CHECK(read(slave,&byte,1) == -1 && errno == EAGAIN);
    PendingWrite w(request);
    using Result = PendingWrite::Result;
    auto short_write = [&](const auto* p,std::size_t n) {
        return write(slave,p,std::min<std::size_t>(7,n));
    };
    CHECK(w.step(short_write) == Result::pending);
    CHECK(w.step([](const auto*,std::size_t){ errno = EAGAIN; return -1; }) == Result::pending);
    for (int i=0;i<4;++i) CHECK(w.step(short_write) == Result::pending);
    CHECK(w.step(short_write) == Result::complete);
    auto exact = [](int fd,auto& buf) {
        std::size_t done=0;
        while (done<buf.size()) {
            pollfd p{fd,POLLIN,0};
            CHECK(poll(&p,1,500)==1);
            auto n = read(fd,buf.data()+done,buf.size()-done);
            CHECK(n>0);
            done+=n;
        }
        for (auto v : buf) std::cout << std::hex << std::setfill('0') << std::setw(2) << +v;
        std::cout << std::dec << '\n';
    };
    Request tx{};
    std::cout << "PTY_TX=";
    exact(master,tx);
    CHECK(tx == request);
    CHECK(write(master,reply.data(),reply.size()) == 26);
    Reply rx{};
    std::cout << "PTY_RX=";
    exact(slave,rx);
    CHECK(rx == reply && feed(s,rx.data(),rx.size(),50)==1);
    CHECK(s.ack()==Session::Ack::accepted);
    PendingWrite tail(s.heartbeat());
    CHECK(tail.step(short_write) == Result::pending);
    CHECK(close(master)==0);
    CHECK(tail.step(short_write) == Result::disconnected);
    s.disconnect();
    CHECK(!s.received_ns());
    CHECK(close(slave)==0);
    std::cout << "short_write_cap=7 read_eagain=1 injected_write_eagain=1 disconnected=1\n";
}

int main(int argc,char** argv) {
    try {
        CHECK(argc == 3);
        const auto replies = fixtures(argv[1]);
        const std::string which = argv[2];
        if (which == "fragments") fragments(replies);
        else if (which == "modes") modes(replies);
        else if (which == "pty") pty(replies.front());
        else CHECK(which == "fixtures");
    } catch (const std::exception& ex) {
        std::cerr << "failed: " << ex.what() << '\n';
        return 1;
    }
}
