"""Run the service: ``python -m loom.service --port 8100``."""

import argparse

import uvicorn

from loom.service.app import create_app


def main() -> None:
    parser = argparse.ArgumentParser(prog="python -m loom.service")
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=8100)
    arguments = parser.parse_args()
    uvicorn.run(create_app(), host=arguments.host, port=arguments.port)


if __name__ == "__main__":
    main()
