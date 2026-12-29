/**
 * This file is part of RB.
 *
 * Copyright (C) 2026 XIAPROJECTS SRL
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU Affero General Public License as published
 * by the Free Software Foundation, version 3.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
 * GNU Affero General Public License for more details.
 *
 * You should have received a copy of the GNU Affero General Public License
 * along with this program. If not, see <https://www.gnu.org/licenses/>.
 *
 * RB_UsbHost.h
 * RBP-015: this unit as the USB host of a remote knob (RB-11, RB-12) on its OTG port.
 */
#ifndef RB_USBHOST_H
#define RB_USBHOST_H

/* Once, after the screens are made. If it fails, the instruments go on without the knob */
void RB_UsbHost_Start(void);
#endif
