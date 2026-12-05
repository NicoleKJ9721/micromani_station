"""单页应用静态文件：前端用浏览器路由（/settings、/record……），直接打开或刷新这些地址时返回 index.html。

/api/、/ws 之类的后端路由在挂载前已注册，不会走到这里；带扩展名的资源（/assets/x.js）缺失时仍返回 404，
避免把 HTML 当脚本返回。index.html 一律 no-cache：资源文件名带哈希可长期缓存，但入口页若被浏览器缓存，
更新前端后仍会加载旧版本。
"""
from __future__ import annotations

from pathlib import PurePosixPath

from fastapi.staticfiles import StaticFiles
from starlette.exceptions import HTTPException
from starlette.types import Scope

ENTRY = {"", ".", "index.html"}


class SpaStaticFiles(StaticFiles):
    async def get_response(self, path: str, scope: Scope):
        try:
            response = await super().get_response(path, scope)
            entry = path in ENTRY
        except HTTPException as exc:
            if exc.status_code != 404 or path.startswith("api/") or PurePosixPath(path).suffix:
                raise
            response = await super().get_response("index.html", scope)
            entry = True
        if entry:
            response.headers["Cache-Control"] = "no-cache"
        return response
