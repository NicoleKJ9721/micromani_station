"""单页应用静态文件：前端用浏览器路由（/settings、/record……），直接打开或刷新这些地址时返回 index.html。

/api/、/ws 之类的后端路由在挂载前已注册，不会走到这里；带扩展名的资源（/assets/x.js）缺失时仍返回 404，
避免把 HTML 当脚本返回。
"""
from __future__ import annotations

from pathlib import PurePosixPath

from fastapi.staticfiles import StaticFiles
from starlette.exceptions import HTTPException
from starlette.types import Scope


class SpaStaticFiles(StaticFiles):
    async def get_response(self, path: str, scope: Scope):
        try:
            return await super().get_response(path, scope)
        except HTTPException as exc:
            if exc.status_code != 404 or path.startswith("api/") or PurePosixPath(path).suffix:
                raise
            return await super().get_response("index.html", scope)
