#!/bin/sh
# node_tool-un uçdan-uca testi: node_emu (real vaxt, UDP) STM32 ilə eyni firmware qatlarını işlədir
# (can_node → node_sys → axis_*, param_store RAM "flash"-da, -s ilə faylda). Real lövhənin quraşdırma
# ardıcıllığını yoxlayır: parametr yaz → SAVE → REBOOT → yenidən oxu, ID dəyiş, backup/restore,
# proses yenidən başlayanda flash-ın qalması, RESET_PARAMS, ENABLE/MOVE/DISABLE, identifikasiya (IDENT).
#
#   sh tools/test_node_tool.sh        (make test-tool)
set -u
cd "$(dirname "$0")/.." || exit 2

PORT=$((47300 + $$ % 500))
DIR=$(mktemp -d)
EMU_PID=
PASS=0
FAIL=0
T="./build/node_tool -i udp:$PORT"

cleanup() {
    [ -n "$EMU_PID" ] && kill "$EMU_PID" 2>/dev/null && wait "$EMU_PID" 2>/dev/null
    rm -rf "$DIR"
}
trap cleanup EXIT INT TERM

start_emu() {
    ./build/node_emu -i "udp:$PORT" -q -s "$DIR" >"$DIR/emu.log" 2>&1 &
    EMU_PID=$!
    sleep 0.5
}

stop_emu() {
    kill "$EMU_PID" 2>/dev/null
    wait "$EMU_PID" 2>/dev/null
    EMU_PID=
}

# check AD GÖZLƏNİLƏN_RC GREP_NÜMUNƏSİ(boş ola bilər) -- komanda...
check() {
    name=$1 want_rc=$2 pat=$3
    shift 3
    out=$("$@" 2>&1)
    rc=$?
    if [ "$rc" -eq "$want_rc" ] && { [ -z "$pat" ] || printf '%s\n' "$out" | grep -q -- "$pat"; }; then
        PASS=$((PASS + 1))
        printf '  ok    %s\n' "$name"
    else
        FAIL=$((FAIL + 1))
        printf '  XƏTA  %s (rc %s, gözlənilən %s, nümunə "%s")\n' "$name" "$rc" "$want_rc" "$pat"
        printf '%s\n' "$out" | sed 's/^/        | /'
    fi
}

echo "test_node_tool: node_emu UDP $PORT, flash: $DIR"
start_emu

echo "[1] kəşf və diaqnostika"
check "scan: 6 node"                 0 "6 node tapıldı"         $T scan
check "info: reset səbəbi POWER"     0 "POWER"                  $T info 1
check "info: firmware versiyası"     0 "1.0.0"                  $T info 5
check "naməlum node cavab vermir"    1 "cavab vermir"           $T info 42

echo "[2] parametrlər"
check "set i_max 2.5 A"              0 "i_max = 2.5 A"          $T set 1 i_max 2.5
check "set diapazondan kənar rədd"   1 "ERR_ARG"                $T set 1 i_max 99
check "yalnız oxu parametr"          2 "yalnız oxunur"          $T set 1 vbus 3
check "naməlum parametr"             2 "naməlum"                $T get 1 foo
check "nömrə ilə oxu (0x12)"         0 "i_max = 2.5 A"          $T get 1 0x12
check "-r: xam dəyər"                0 "i_max = 2500"           ./build/node_tool -i udp:$PORT -r get 1 i_max

echo "[3] SAVE / REBOOT"
check "save"                         0 "save: OK"               $T save 1
check "save təkrar (dəyişiklik yox)" 0 "save: OK"               $T save 1
check "reboot: SOFTWARE"             0 "(SOFTWARE)"             $T reboot 1
check "reboot-dan sonra i_max qalıb" 0 "i_max = 2.5 A"          $T get 1 i_max
check "PARAMS_LOADED"                0 "0x00000001"             $T get 1 sys_flags

echo "[4] node ID"
check "set-id mövcud ID-yə rədd"     1 "artıq bus-da var"       $T set-id 2 1
check "set-id 2 → 9"                 0 "node 9 qalxdı"          $T set-id 2 9
check "köhnə ID cavab vermir"        1 ""                       $T get 2 node_id
check "yeni ID: node_id = 9"         0 "node_id = 9"            $T get 9 node_id

echo "[5] backup / restore"
check "backup"                       0 "parametr yazıldı"       $T backup 1 "$DIR/j1.txt"
check "i_max dəyiş"                  0 "i_max = 1 A"            $T set 1 i_max 1
check "restore"                      0 "parametr yazıldı"       $T restore 1 "$DIR/j1.txt"
check "restore-dan sonra i_max"      0 "i_max = 2.5 A"          $T get 1 i_max
check "başqa növ lövhəyə restore"    1 "başqa növ"              $T restore 5 "$DIR/j1.txt"

echo "[6] hərəkət"
check "enable"                       0 "enable: OK"             $T enable 1
check "aktiv oynaqda save rədd"      1 "ERR_STATE"              $T save 1
check "aktiv oynaqda reboot rədd"    1 "ERR_STATE"              $T reboot 1
check "move 30°"                     0 "move: OK"               $T move 1 30
sleep 1.5
check "mövqe ≈ 30°"                  0 " 30\.0"                 $T info 1
check "disable"                      0 "disable: OK"            $T disable 1
check "step: enable"                 0 "enable: OK"             $T enable 5
check "step: move -20°"              0 "move: OK"               $T move 5 -20
sleep 1.2
check "step: mövqe ≈ -20°"           0 "-20\.0"                 $T info 5
check "step: disable"                0 "disable: OK"            $T disable 5

echo "[6b] identifikasiya (DC: motor + reduktor)"
check "ident: OK, J konfiq.-a ±5%"   0 "^  J .*([-+][0-4]\.[0-9]%)" $T ident 1 --yes
$T set 1 r 3 >/dev/null
check "ident --apply: səhv R düzəlir" 0 "^r = [12]"             $T ident 1 --apply --yes
check "r konfiqurasiyada"            0 "r = [12]"               $T get 1 r
check "Ctrl+C: DISABLE göndərilir"   1 "dayandırıldı: Ctrl+C"   sh -c "$T ident 1 --yes & p=\$!; sleep 0.5; kill -INT \$p; wait \$p"
check "id_state = FAILED / ABORT"    0 "0103$"                  $T get 1 id_state
check "Ctrl+C-dən sonra oynaq off"   0 "vəziyyət *off"          $T info 1
$T enable 1 >/dev/null
check "aktiv oynaqda rədd"           1 "aktivdir"               $T ident 1 --yes
$T disable 1 >/dev/null
check "step-də yoxdur"               1 "yalnız DC"              $T ident 5
check "--save --apply-sız"           2 "yalnız --apply ilə"     $T ident 1 --save

echo "[7] proses yenidən başlayır (qida söndü/yandı): flash qalır"
stop_emu
start_emu
check "J2 hələ də ID 9-da"           0 "node_id = 9"            $T get 9 node_id
check "i_max qalıb"                  0 "i_max = 2.5 A"          $T get 1 i_max
check "reset səbəbi POWER"           0 "0x00000001"             $T get 1 reset_cause

echo "[8] RESET_PARAMS"
check "reset-params"                 0 "reset-params: OK"       $T reset-params 9
check "reboot: default ID-də tapılır" 0 "ID 2-də qalxdı"        $T reboot 9
check "default ID 2"                 0 "node_id = 2"            $T get 2 node_id

stop_emu
echo "$PASS keçdi, $FAIL uğursuz"
[ "$FAIL" -eq 0 ]
