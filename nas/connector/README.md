# NAS 커넥터 설치 (DS920+, Container Manager)

1. NAS에 SSH로 접속해서 작업 폴더와 코드를 받는다.
   ```
   mkdir -p /volume1/nasconn/work && cd /volume1/nasconn
   git clone --depth 1 --filter=blob:none --sparse -b junpilot https://github.com/zent1216/openpilot.git src
   cd src && git sparse-checkout set nas/connector && cd nas/connector
   ```
2. 비밀 경로를 만들고 컨테이너를 실행한다.
   ```
   SECRET=$(head -c 32 /dev/urandom | base64 | tr -dc 'A-Za-z0-9' | head -c 40); echo "$SECRET" > /volume1/nasconn/secret.txt
   sudo docker build -t nasconn .
   sudo docker run -d --name nasconn --restart unless-stopped -p 127.0.0.1:8765:8765 \
     -e NAS_SECRET="$SECRET" -e NAS_ROOT=/work -v /volume1/nasconn/work:/work nasconn
   ```
3. Tailscale Funnel로 HTTPS 주소를 연다.
   ```
   sudo tailscale funnel --bg 8765
   ```
   (처음이면 Tailscale 관리 페이지에서 Funnel 허용을 켜라는 안내가 나온다)
4. claude.ai 설정 → 커넥터 → 사용자 지정 커넥터 추가 →
   `https://<NAS의 tailscale 주소>/<secret.txt 내용>/mcp`
