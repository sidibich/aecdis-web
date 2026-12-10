/** @type {import('tailwindcss').Config} */
export default {
  content: [\"./index.html\", \"./src/**/*.{js,ts,jsx,tsx}\"],
  theme: { extend: { colors: {
    'chart-day-land': '#F0E6C8', 'chart-day-shallow': '#B4D2FF', 'chart-day-deep': '#FFFFFF', 'chart-day-vshallow': '#64B4FF', 'chart-day-intertidal': '#C8B48C', 'chart-day-contour': '#0064C8', 'chart-day-sounding': '#000000', 'chart-day-light': '#FFFF00', 'chart-day-buoy-red': '#FF0000', 'chart-day-buoy-green': '#00C800', 'chart-day-buoy-yellow': '#FFFF00', 'chart-day-buoy-black': '#000000',
    'chart-night-land': '#3C321E', 'chart-night-shallow': '#002850', 'chart-night-deep': '#000014', 'chart-night-vshallow': '#003C78', 'chart-night-intertidal': '#322814', 'chart-night-contour': '#0064C8', 'chart-night-sounding': '#C8C8C8', 'chart-night-light': '#FFFF64', 'chart-night-buoy-red': '#FF6464', 'chart-night-buoy-green': '#64FF64', 'chart-night-buoy-yellow': '#FFFF64', 'chart-night-buoy-black': '#969696',
  } } },
  plugins: [],
}
