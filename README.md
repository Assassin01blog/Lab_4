# Lab_4
## Kequirements
C++17

## Run
# Базовый режим (DFS + BFS, две строки — то, что проверяет check.py)
`solution.exe input.txt output.txt`

#### Повышенный уровень: + Дейкстра (третья строка DIJ), BMP, тайминги
`solution.exe input.txt output.txt --mode adv --draw personal.bmp`

#### Только замеры (в output ничего)
`solution.exe input.txt output.txt --mode bench`

#### Рисование BMP (без изменения выходного файла)
`solution.exe input.txt output.txt --draw maze.bmp`

#### Тайминги в stderr
`solution.exe input.txt output.txt --time`

#### Анимация (кадры BMP в anim/<algo>/)
`solution.exe --anim input.txt --mode adv --anim-algo all --anim-dir anim --anim-fps 25 --anim-sec 10`

#### Генератор лабиринтов
`solution.exe --gen W H seed loops ORDER out.txt`

- input.txt — входной файл
- output.txt — Выходной файл
- --mode bench — модификация, для времени
- --anim-algo all — модификация, которая заставляет выполнять все алгоритмы
- --anim-dir anim — папку куда отправляется кадры 
- --anim-fps 25 — обновление кадров в секунду
- --anim-sec 10 — предположительное время для ролика, и подгоняет количество кадров к предположительному времени
- --draw maze.bmp — Рисунок работы
- --mode adv — модификация Дейкстра (третья строка DIJ), BMP, тайминги
  
## Example
`solution.exe input.txt output.txt`
