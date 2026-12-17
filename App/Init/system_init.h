#ifndef SYSTEM_INIT_H
#define SYSTEM_INIT_H

void InitTask(void *argument);
void Board_Init(void);

void Base_Init(void);
void Ipc_Init(void);
/* Register ports before binding motor and module callbacks. */
void Comm_Register(void);
void Motor_Init(void);
void Module_Init(void);
/* Start reception only after callbacks and tasks are ready. */
void Comm_Start(void);

#endif
