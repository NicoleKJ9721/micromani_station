"""测试默认不读仓库里的 config/overrides.yaml（网页改过的参数不影响测试）；需要的测试自己设环境变量。"""
import os

os.environ.setdefault("MICROMANI_NO_OVERRIDES", "1")
