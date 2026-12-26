# 不經 docker compose、由 systemd 的使用者服務（不用 sudo）在開機時自動跑的：env_autostart（autostart.sh）、env_qgc（qgc.sh）。
# 由 env.sh 載入。使用者服務在沒登入時也會跑，前提是這個帳號開了 linger。
UNIT_DIR=$HOME/.config/systemd/user

need_linger() {
  if [[ $(loginctl show-user "$USER" -p Linger --value 2> /dev/null) != yes ]]; then
    die "這個帳號沒開 linger，沒登入時使用者服務不會跑。要先：sudo loginctl enable-linger $USER"
  fi
}

# ---------- 開機自動起服務：orca.service ----------

env_autostart() {
  local unit=orca.service services="${CAMERAS[*]} ${SERVICES[*]}"
  case $1 in
    enable)
      need_linger
      mkdir -p "$UNIT_DIR"
      cat > "$UNIT_DIR/$unit" << EOF
# 由 $DEPLOY/autostart.sh 產生
[Unit]
Description=Orca：開機起相機、偵測、飛控（deploy/jetson）

[Service]
Type=oneshot
RemainAfterExit=yes
WorkingDirectory=$PWD
# 使用者服務不能直接排在 docker.service 後面，等 docker 能用。
# sg docker：使用者的 systemd 是開機時啟動的，install.sh 把帳號加進 docker 群組之後、重開機之前，
# 它沒有 docker 群組，直接跑 docker 會沒有權限
ExecStartPre=/usr/bin/sg docker -c 'until docker info > /dev/null 2>&1; do sleep 2; done'
ExecStart=/usr/bin/sg docker -c 'docker compose up -d --no-build $services'
TimeoutStartSec=300

[Install]
WantedBy=default.target
EOF
      systemctl --user daemon-reload
      systemctl --user enable "$unit"
      echo "已啟用：下次開機自動起 $services" ;;
    disable)
      systemctl --user disable "$unit" 2> /dev/null || true
      echo '已停用（已經在跑的容器不動）' ;;
    status) systemctl --user status "$unit" --no-pager || true ;;
  esac
}

# ---------- 岸上的 QGC：orca-mavproxy.service、orca-qgc-relay.service ----------
# 原理、注意事項見 ../qgc.sh 檔頭。
# - mavproxy 用 pip 裝在 ~/.local/opt/mavproxy（--target，不動 ~/.local 裡別人在用的 pymavlink），版本跟模擬的一樣（docker/sim.Dockerfile）。
# - 要不要開是每台 Jetson 自己的設定：在這台的 .env（不進 git、update.sh 不動，見 compose.yaml 開頭）
#   加一行 FCU_URL=…，compose 的 fc_adapter 讀它；沒有這行就照舊直接開 if00。
# - 兩個不能同時開 if00（一個序列埠兩個程式讀，封包會被拆給兩邊），所以啟用、停用都會照順序重開 fc_adapter。
MAVPROXY_DIR=$HOME/.local/opt/mavproxy
FCU_LINE='FCU_URL=udp://127.0.0.1:14551@'
QGC_UNITS='orca-mavproxy.service orca-qgc-relay.service'

# 飛控的序列埠：跟 mavros 一樣讀 mavros_serial.yaml 的 fcu_url，換飛控只改那裡（之後 systemctl --user restart orca-mavproxy）
fcu_device() {
  local dev
  dev=$(sed -n 's|^ *fcu_url: *"serial://\([^:"]*\).*|\1|p' ../../src/orca_bridge/config/mavros_serial.yaml)
  [[ $dev == /dev/* ]] || { echo "讀不到 mavros_serial.yaml 的 fcu_url" >&2; return 1; }
  echo "$dev"
}

# .env 拿掉 FCU_URL 那行（其他設定不動）
drop_fcu_url() {
  [[ -f .env ]] || return 0
  sed -i.bak '/^FCU_URL=/d' .env
  rm .env.bak
}

# 重開 fc_adapter 會讓飛控上鎖：有程式在控制船、飛控解鎖著就不做
qgc_refuse_if_busy() {
  local what
  if [[ -n $(docker ps -q --filter label=com.docker.compose.project=orca --filter label=com.docker.compose.oneoff=True) ]]; then
    die '有任務、鍵盤操控之類的程式在跑，先結束它（./stop.sh）'
  fi
  if what=$(busy "$PROJECT"); then die "${what}在跑，先結束它（./stop.sh）"; fi
  if [[ $(vehicle "$PROJECT") == armed ]]; then die '飛控解鎖著，先上鎖'; fi
}

# fc_adapter 在跑才重開（讀新的 .env），沒在跑就不動，下次 up.sh 或開機時自然會讀到
recreate_fc_adapter() {
  if [[ -n $(container "$PROJECT" fc_adapter) ]]; then
    echo "重開 fc_adapter（$1）"
    docker compose up -d --no-deps --no-build fc_adapter
  fi
}

env_qgc() {
  local u
  case $1 in
    enable)
      need_linger
      fcu_device > /dev/null
      qgc_refuse_if_busy
      if [[ ! -f $MAVPROXY_DIR/bin/mavproxy.py ]]; then
        echo "安裝 MAVProxy 到 ${MAVPROXY_DIR}（要上網）"
        pip3 install -q --target "$MAVPROXY_DIR" MAVProxy==1.8.75
      fi

      mkdir -p "$UNIT_DIR"
      cat > "$UNIT_DIR/orca-mavproxy.service" << EOF
# 由 $DEPLOY/qgc.sh 產生
[Unit]
Description=Orca：mavproxy，飛控 if00 分給 mavros（14551）和 QGC 轉送（14570）

[Service]
ExecStart=$PWD/qgc.sh mavproxy
Restart=always
RestartSec=5

[Install]
WantedBy=default.target
EOF
      cat > "$UNIT_DIR/orca-qgc-relay.service" << EOF
# 由 $DEPLOY/qgc.sh 產生
[Unit]
Description=Orca：mavproxy 和岸上 QGC 之間的 UDP 轉送（Wi-Fi 廣播 14550）

[Service]
ExecStart=/usr/bin/python3 -u $PWD/qgc_relay.py
Restart=always
RestartSec=5

[Install]
WantedBy=default.target
EOF
      systemctl --user daemon-reload

      # 先讓 fc_adapter 放開 if00，再讓 mavproxy 開
      drop_fcu_url
      if [[ -s .env && -n $(tail -c1 .env) ]]; then echo >> .env; fi   # 最後一行沒換行就補上
      echo "$FCU_LINE" >> .env
      recreate_fc_adapter '改經 mavproxy 連飛控'
      # shellcheck disable=SC2086
      systemctl --user enable --now $QGC_UNITS
      sleep 3
      env_qgc status ;;

    disable)
      qgc_refuse_if_busy
      # shellcheck disable=SC2086
      systemctl --user disable --now $QGC_UNITS 2> /dev/null || true
      drop_fcu_url
      recreate_fc_adapter '改回直接開 if00'
      echo "已停用。MAVProxy 留在 ${MAVPROXY_DIR}，不要了就整個刪掉" ;;

    status)
      for u in $QGC_UNITS; do
        echo "${u}：$(systemctl --user is-active "$u")（$(systemctl --user is-enabled "$u" 2> /dev/null || echo 沒裝)）"
      done
      if grep -qx "$FCU_LINE" .env 2> /dev/null; then
        echo "fc_adapter 經 mavproxy 連飛控（.env 有 ${FCU_LINE}）"
      else
        echo 'fc_adapter 直接開 if00（.env 沒有 FCU_URL）'
      fi
      echo '--- orca-qgc-relay 最近的紀錄'
      journalctl --user -u orca-qgc-relay -n 5 --no-pager -o cat 2> /dev/null || true ;;
  esac
}
