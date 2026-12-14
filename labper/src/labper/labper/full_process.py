# -*- coding: utf-8 -*-
# ============================================================
# full_process: (시험용, 원본 full_process 는 그대로) 네 프로그램을 차례로 실행 (모두 격자 (3,1) 의 빈 통 하나를 다룸)
#   1) 열기   (labper lid_open) : 빈 통의 닫힌 뚜껑을 돌려 열고 놓는 곳(PLACE_X)에 내려놓기 -> 그리퍼 벌리기
#      (lid_open 1~14단계. 통 잡는 좌표만 비워서 부르므로 통은 잡지 않음. lid_open.py 는 고치지 않음)
#   2) 붓기   (pour_target, 12-14 저녁부터) : A(0,0) 를 잡아(병 위에서 똑바로 내려가) 빈 통에 a g 붓고 제자리에 놓기 -> B(1,0) 은 b g
#      목표량은 손목 J5 로 판단 (저울 입력 없음). 처음 깊이는 들 때 잰 병 무게로 -> 바로 뚜껑 닫기로 (깔때기 기다림 없음)
#   3) 닫기   (lid_close)  : 놓아 둔 뚜껑을 잡아 빈 통에 닫고 잠그기
#   4) 섞기   (shake_move) : 빈 통을 잡아 J6 으로 기울여 섞고 제자리에 놓기
# 각 부분은 원래 프로그램의 run() 을 그대로 부름 (동작, 경로 검사, 기록 모두 원래 코드 그대로).
# 열기는 labper 패키지를 쓰므로 터미널 2 에서 labper 도 source 할 것:
#   source ~/ws_cobot_pjt/R_D2/labper/install/setup.bash
# 부분 사이에는 시작좌표에 들르지 않음 (12-14 저녁): 열기 끝 -> 바로 A 위 / B 위에서 끝 -> 위로 올라가 바로 뚜껑 쪽 /
#   닫기 끝(통 위) -> 위로 올라가 바로 통 위 높은 곳. 부분만 따로 고르면(part=) 예전처럼 시작좌표에서 시작.
# !! 로봇과 그리퍼가 움직임. 비상정지 버튼에 손을 두고 실행할 것 !!
#
# [실행] (준비는 pour_move 와 같음). 붓기가 있으면 a= b= (병마다 부을 자갈 g) 를 꼭 줌. 한 병만 부으려면 a= 또는 b= 하나만
#   ros2 run labper full_process a=120 b=120             동작마다 Enter
#   ros2 run labper full_process a=120 b=120 auto            처음에 Enter 한 번 -> 열기, 붓기, 닫기, 섞기 끝까지 자동 (깔때기 기다림 없음)
#                                               (뚜껑이 목표보다 높게 걸렸을 때 등의 확인 질문만 그대로 남음)
#   ros2 run labper full_process a=120 b=120 nonstop         Enter 없이 바로: 5초 세고 출발해 끝까지 (auto 와 같고 시작 Enter 만 없음)
#                                               (위의 확인 질문은 안전 때문에 그대로 남음)
#   ... nocheck                                  시작 전 통 확인을 건너뜀
#   가상 로봇은 그리퍼가 없어 늘 "있음". 시험할 때는 RD2_SIM_MISSING=B,통 처럼 없는 자리를 줌
#   ros2 run labper full_process part=lid,shake  고른 부분만 (붓기 없으면 a= b= 필요 없음) (open, pour, lid, shake 중에서, 순서는 항상 열기->붓기->닫기->섞기)
# [중단] Ctrl+C : 그 자리에서 멈추고 종료. 다시 할 때는 part= 로 남은 부분만
# [기록] 부분별 기록(runs/steps, lid_*, shake_*)에 더해 full_runs.csv 에 통합 실행 1번당 1줄
#        (열기는 단계별 csv 가 없고, full_runs.csv 의 "한 부분" 에 open 으로만 남음)
# ============================================================
import datetime
import builtins
import sys
import time

import rclpy
from rclpy.signals import SignalHandlerOptions
import DR_init

from labper import lid_close, pour_move, pour_target, run_signal, shake_move
from labper.pour_move import ROBOT_ID, RunLog, append_csv, r2, stop_robot

def open_lid(node, auto, log):
    """labper 의 lid_open 을 고치지 않고 그대로 부름 (1번 뚜껑 = 격자 (3,1) 빈 통).
    통 잡는 좌표(BODIES)만 비워서, 뚜껑을 열어 놓는 곳에 내려놓고 그리퍼를 벌리는 데(1~14단계)까지만 함"""
    try:
        from labper import lid_open
    except ImportError:
        raise RuntimeError("labper 패키지를 못 찾음: source ~/ws_cobot_pjt/R_D2/labper/install/setup.bash")
    lid_open.BODIES = {}
    run_signal.phase("open 뚜껑 열고 내려놓기")    # lid_open 은 자기 단계 신호를 내지 않음
    lid_open.run(node, 1, auto, None, 1.0, None)


PARTS = {
    "open": ("뚜껑 열고 내려놓기 (빈 통)", "open_", open_lid, lambda log, res, err: None),
    "pour": ("붓기 (A, B -> 빈 통, 목표량)", "", None, lambda log, res, err: log.finish(res, err, "통합 실행")),   # run 은 main 에서 (목표량)
    "lid": ("뚜껑 닫기", "lid_", lid_close.run, lambda log, res, err: lid_close.write_run(log, res, err, "통합 실행")),
    "shake": ("통 잡고 기울여 섞기", "shake_", shake_move.run,
              lambda log, res, err: shake_move.write_run(log, res, err, "통합 실행")),
}
ORDER = ["open", "pour", "lid", "shake"]
WHERE = {"A": "A 자리 (격자 0,0)", "B": "B 자리 (격자 1,0)", "통": "빈 통 자리 (격자 3,1)"}


class Missing(RuntimeError):
    pass


def check_bottles(node, auto, chosen, goals):
    """시작 전 통 확인 (12-14 사용자): 들지 않고 잡았다 바로 놓아 봄. 하나라도 없으면 Missing 을 내서 아무것도 시작하지 않음"""
    need = set(goals) if "pour" in chosen else set()
    if any(n in chosen for n in ("open", "lid", "shake")):
        need.add("통")
    found = {}
    if need & {"A", "B"}:
        pour_move.run(node, auto, RunLog(auto, prefix="check_"), bottles="".join(b for b in "AB" if b in need), check=found)
    if "통" in need:
        shake_move.run(node, auto, RunLog(auto, prefix="check_"), check=found)
    missing = [b for b in ("A", "B", "통") if b in found and not found[b]]
    if missing:
        print("\n" + "!" * 60, flush=True)
        for b in missing:
            print(f"!! 통이 없음: {WHERE[b]}", flush=True)
        print("!! 통을 넣고 처음부터 다시 실행하세요. 작업을 시작하지 않고 끝냄", flush=True)
        print("!" * 60, flush=True)
        raise Missing("통이 없음: " + ", ".join(WHERE[b] for b in missing))
    print("통 확인: 모두 있음 -> 작업 시작", flush=True)
WORDS = ("auto", "nonstop", "nocheck")   # = 없이 쓰는 옵션
NONSTOP_WAIT = 5      # nonstop: 출발 전에 세는 초 (이때 Ctrl+C 로 취소)
STEP_ASK = "Enter 를 누르면 진행"   # 각 프로그램이 단계마다 묻는 말


def skip_step_asks():
    """auto: 각 프로그램(pour_move, lid_close, shake_move)은 그대로 두고, 단계 진행을 묻는 Enter 만 건너뜀.
    다른 질문(뚜껑이 걸렸을 때 확인 등)은 그대로 물어봄"""
    real_input = builtins.input

    def ask(prompt=""):
        if STEP_ASK in str(prompt):
            print(str(prompt).replace(f"  - {STEP_ASK}", ""), flush=True)
            return ""
        return real_input(prompt)

    builtins.input = ask
    return real_input


def main():
    args = [{"non_stop": "nonstop", "non-stop": "nonstop"}.get(a.lower(), a.lower() if a.lower() in WORDS else a)
            for a in sys.argv[1:]]   # non_stop 처럼 써도 됨 (12-14 사용자가 non_stop 으로 쳐서 Enter 단계 실행이 됨)
    bad = [a for a in args if "=" not in a and a not in WORDS and not a.startswith("-")]
    if bad:   # 모르는 말은 조용히 무시하지 않고 멈춤 (잘못 쳐서 auto 가 꺼진 채 도는 일 막기)
        sys.exit(f"모르는 말: {', '.join(bad)}  (쓸 수 있는 것: {', '.join(WORDS)}, a=, b=, part=...)")
    nonstop = "nonstop" in args      # 시작 Enter 도 없이 5초 세고 출발
    auto = "auto" in args or nonstop
    chosen = ORDER
    for a in [a for a in args if a.startswith("part=")]:
        names = [n.strip() for n in a[5:].split(",") if n.strip()]
        if not names or any(n not in PARTS for n in names):
            sys.exit("쓰는 법: part=open,pour,lid,shake 중에서 고르기 (예: part=lid,shake)")
        chosen = [n for n in ORDER if n in names]
    goals, P = {}, None
    if "pour" in chosen:
        usage = ("쓰는 법: full_process a=120 b=120 [auto|nonstop] [part=...] [hi_start=자동] [tol=5]  "
                 "(a·b = 병마다 부을 자갈 g, 하나만 주면 그 병만)")
        opts = dict(a.split("=", 1) for a in args if "=" in a and not a.startswith("part="))
        try:
            for k in ("a", "b"):
                if k in opts:
                    goals[k.upper()] = float(opts.pop(k))
            P = pour_target.parse_params(opts)
        except ValueError as e:
            sys.exit(usage + f"  ({e})")
        if not goals or opts or not all(10 <= g <= 320 for g in goals.values()):
            sys.exit(usage + (f"  (모르는 옵션: {', '.join(opts)})" if opts else "  (a·b 는 10~320 g)"))
        print("붓기 목표: " + ", ".join(f"{k} {g:g} g" for k, g in goals.items()), flush=True)

    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node("full_process", namespace=ROBOT_ID)
    DR_init.__dsr__node = node
    t0 = time.monotonic()
    run_id = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
    done, times, result, error, code = [], {}, "오류", "", 1
    sig = None
    mode = ""
    if auto:
        print(f"자동 실행: {' -> '.join(PARTS[n][0] for n in chosen)}", flush=True)
        print("!! 로봇과 그리퍼가 끝까지 멈추지 않고 움직임. 비상정지 버튼에 손을 둘 것 !!", flush=True)
        try:
            if nonstop:
                for n in range(NONSTOP_WAIT, 0, -1):
                    print(f"{n}초 뒤 출발 (Ctrl+C = 취소)", flush=True)
                    time.sleep(1.0)
            else:
                input("Enter 를 누르면 시작 (Ctrl+C = 취소)")
        except (KeyboardInterrupt, EOFError):
            print("\n취소", flush=True)
            node.destroy_node()
            rclpy.shutdown()
            sys.exit(1)
        skip_step_asks()
    sig = run_signal.RunSignal("full_process").start()    # 통합 실행 전체를 한 번에 녹화 (/labper/run)
    try:
        if "nocheck" not in args:
            print("\n========== [시작 전] 통이 있는지 확인 ==========", flush=True)
            check_bottles(node, auto, chosen, goals)
        for k, name in enumerate(chosen, 1):
            title, prefix, run, write = PARTS[name]
            if name == "pour":
                run = lambda node, auto, log, **kw: pour_target.run_full(node, auto, log, goals, P, sig.run_id, **kw)
            # 부분 사이에 시작좌표 들르지 않기 (12-14 저녁 사용자: 쓸데없는 궤적 빼기, 백업 backup_20261214_1740)
            prev = chosen[k - 2] if k > 1 else None
            nxt = chosen[k] if k < len(chosen) else None
            kw = {"pour": {"from_here": prev == "open", "to_home": nxt != "lid"},
                  "lid": {"from_here": prev == "pour"}, "shake": {"from_here": prev == "lid"}}.get(name, {})
            print(f"\n========== [{k}/{len(chosen)}] {title} ==========", flush=True)
            log = RunLog(auto, prefix=prefix)
            res, err = "오류", ""
            try:
                run(node, auto, log, **kw)
                res = "완료"
            except (KeyboardInterrupt, EOFError):
                res, err = "중단", "Ctrl+C"
                raise
            except Exception as e:
                err = str(e)
                raise
            finally:
                log.end(res)
                mode = log.mode or mode
                times[name] = sum(r[2] for r in log.rows)
                try:
                    write(log, res, err)
                except OSError as e:
                    print(f"기록 실패: {e}", flush=True)
            done.append(name)
        code, result = 0, "완료"
        print("\n========== 모두 완료 ==========", flush=True)
    except (KeyboardInterrupt, EOFError):
        print("\n중단", flush=True)
        result, error = "중단", "Ctrl+C"
        stop_robot(node)
    except Missing as e:
        result, error = "통 없음", str(e)
    except Exception as e:
        print(f"\n오류로 멈춤: {e}", flush=True)
        error = str(e)
        stop_robot(node)
    finally:
        sig.stop(result)      # 동작이 끝났으니 녹화도 끝 (메모 입력 시간은 빼기)
        note = ""
        if result == "완료" and not auto:
            try:
                note = input("메모 (예: 부은 양, 뚜껑 상태, 섞인 정도. 없으면 Enter): ").strip()
            except (KeyboardInterrupt, EOFError):
                pass
        left = [n for n in chosen if n not in done]
        row = {"실행ID": run_id, "날짜": datetime.datetime.now().strftime("%Y-%m-%d %H:%M:%S"), "로봇": mode,
               "auto": int(auto), "결과": result, "오류/중단 내용": error,
               "한 부분": ",".join(done), "못 한 부분": ",".join(left),
               "전체 시간(s)": r2(time.monotonic() - t0),
               "붓기 동작(s)": r2(times.get("pour")), "뚜껑 동작(s)": r2(times.get("lid")),
               "섞기 동작(s)": r2(times.get("shake")), "메모": note}
        try:
            append_csv("full_runs.csv", row)
            print(f"기록: full_runs.csv (전체 {row['전체 시간(s)']} s)", flush=True)
        except OSError as e:
            print(f"기록 실패: {e}", flush=True)
        if left and result != "완료":
            print(f"다시 할 때: ros2 run labper full_process part={','.join(left)}", flush=True)
        node.destroy_node()
        rclpy.shutdown()
    sys.exit(code)


if __name__ == "__main__":
    main()
