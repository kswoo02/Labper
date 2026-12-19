# MinIO 접속 방법

실행 기록(`runs/날짜/*.jsonl`)과 HMI 로그(`hmi_logs/`)가 MinIO 버킷 `rd2-runs` 에 있다.
저장소가 공개라 **키와 비밀번호는 이 문서에 적지 않는다.** 서버를 가진 팀원에게 직접 받는다.

## 1. 서버 PC (데이터를 가진 PC)

- MinIO 가 켜져 있어야 한다. 처음이면 `bash backend/minio/setup.sh`.
- 지금 서버 IP: `172.24.1.217` (2026-12-14 기준). 와이파이에 다시 붙으면 바뀔 수 있으니 `hostname -I` 의 첫 번째 주소로 확인한다.
- 키는 저장소 루트 `.env` 의 `RD2_S3_ACCESS_KEY`, `RD2_S3_SECRET_KEY`.

## 2. 접속하는 PC: 연결부터 확인

```bash
ping -c 3 172.24.1.217
curl -m 3 -i http://172.24.1.217:9100/minio/health/live      # HTTP/1.1 200 OK 면 연결됨
```

둘 다 안 되면 와이파이가 기기끼리의 통신을 막는 것일 수 있다(학교·회사 와이파이에서 흔함).
휴대폰 핫스팟이나 같은 공유기를 쓰고, 서버 IP 를 다시 확인한다.

## 3. .env 만들기

저장소 맨 위에 `.env` 파일을 직접 만들고 아래 값을 채운다 (`.env` 는 git 에 안 올라간다).

```
RD2_S3_ENDPOINT=http://172.24.1.217:9100
RD2_S3_BUCKET=rd2-runs
RD2_S3_ACCESS_KEY=(받은 값)
RD2_S3_SECRET_KEY=(받은 값)
```

`.env` 는 커밋하지 않는다(`.gitignore` 에 있음).

## 4-1. 브라우저로 보기

`http://172.24.1.217:9101` 을 열고 Access Key / Secret Key 로 로그인한다.
(화면이 열리는 것만 확인함. 로그인해서 파일을 보는 것은 확인 안 함.)

## 4-2. 터미널로 받기 (curl 만 있으면 됨)

```bash
set -a; . ./.env; set +a
AUTH=(--aws-sigv4 "aws:amz:us-east-1:s3" --user "$RD2_S3_ACCESS_KEY:$RD2_S3_SECRET_KEY")

# 목록 (날짜 폴더 하나)
curl -s "${AUTH[@]}" "$RD2_S3_ENDPOINT/$RD2_S3_BUCKET?list-type=2&prefix=runs/20261213/" \
  | grep -oP '(?<=<Key>)[^<]*'

# 파일 하나 받기 (KEY 는 위 목록의 한 줄. 한글 이름은 주소용으로 바꿔야 함)
KEY='runs/20261213/파일이름.jsonl'
ENC=$(python3 -c 'import sys,urllib.parse as u;print(u.quote(sys.argv[1]))' "$KEY")
curl "${AUTH[@]}" -o "$(basename "$KEY")" "$RD2_S3_ENDPOINT/$RD2_S3_BUCKET/$ENC"
```

## 4-3. HMI·웹에서 쓰기

`backend`(웹 서버·수집기)만 `.env` 를 읽고 `mcli` 를 부른다. HMI 는 웹 서버에 묻는다 (주소는 `RD2_API_URL`, 기본 `http://127.0.0.1:8000`). `mcli` 가 `~/.cn7/minio/current/mcli` 에 없으면
`RD2_MCLI=/mcli/의/경로` 를 지정한다. `mcli` 는 MinIO 클라이언트(`mc`)와 같은 방식이다(`mc` 로 되는지는 확인 안 함).

## 권한

받은 키(`rd2_recorder`)는 `rd2-runs` 버킷의 **읽기와 올리기**만 된다. 지우기는 안 된다.
