/**
 * T-02：MJPEG 流图片。卸载或换地址时显式清空 src——浏览器对已移出 DOM 的 <img> 不一定立即断开流，
 * 长连接会一直占着同主机的连接名额（HTTP/1.1 每主机 6 条，所有标签页共用）。
 */
import { useEffect, useRef, type ImgHTMLAttributes } from 'react'

export function LiveStreamImage({ src, ...rest }: ImgHTMLAttributes<HTMLImageElement> & { src: string }) {
  const ref = useRef<HTMLImageElement | null>(null)
  useEffect(() => {
    const el = ref.current
    return () => {
      // 换地址时 React 已经写入新 src（浏览器会自己放弃旧请求），只在卸载（属性仍是旧地址）时清空
      if (el && el.getAttribute('src') === src) el.src = ''
    }
  }, [src])
  return <img ref={ref} src={src} {...rest} />
}
